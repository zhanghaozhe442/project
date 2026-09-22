#!/usr/bin/env python3
"""
三环稳定索引跟踪 - 摄像头实时检测
固定ID跟踪：1/2/3号各自独立，消失再出现恢复原编号
检测到三个圆环时强制从左到右为 1, 2, 3
"""

import sys
import os
import math
import time
import argparse

import cv2
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
sys.path.insert(0, PROJECT_DIR)

from agv_vision.ring_detector import RingDetector


# ============================================================
#  RingTracker: 固定 ID 跟踪器
# ============================================================

class RingTracker:
    """
    对检测到的圆环目标维护固定 ID (1..max_id)。
    
    - 每个圆环有固定的 ID，不随位置变化重新分配
    - 1消失 → 显示 [2, 3]；3消失 → 显示 [1, 2]
    - 消失后重现 → 恢复原编号
    - 检测到三个圆环时，强制从左到右分配为 1, 2, 3
    """

    def __init__(self, max_id=3, match_dist=90.0,
                 lost_frames=8, ghost_frames=30):
        self.max_id = max_id
        self.match_dist = match_dist
        self.lost_frames = lost_frames
        self.ghost_frames = ghost_frames

        # 活跃轨迹: [{'id', 'x', 'y', 'r', 'missed'}, ...]
        self.active = []
        # 幽灵记忆: [{'id', 'x', 'y', 'r', 'age'}, ...]
        self.ghosts = []

    def reset(self):
        self.active = []
        self.ghosts = []

    def update(self, dets):
        """
        用当前帧检测结果更新跟踪状态。
        返回: 本帧有效轨迹列表 [{'id','x','y','r'}, ...]
        """
        dets = list(dets)
        n_det = len(dets)
        n_act = len(self.active)

        # ---- 1) 最近邻匹配 (全局最优) ----
        matched_det = [-1] * n_det
        matched_act = [False] * n_act

        pairs = []
        for i, t in enumerate(self.active):
            for j, d in enumerate(dets):
                dist = math.hypot(t['x'] - d[0], t['y'] - d[1])
                if dist < self.match_dist:
                    pairs.append((dist, i, j))
        pairs.sort(key=lambda p: p[0])

        for _dist, i, j in pairs:
            if matched_act[i] or matched_det[j] != -1:
                continue
            matched_act[i] = True
            matched_det[j] = i

        # ---- 2) 更新已匹配轨迹 / 处理丢失轨迹 ----
        new_active = []
        for i, t in enumerate(self.active):
            if matched_act[i]:
                j = next(j for j, mi in enumerate(matched_det) if mi == i)
                x, y, r = dets[j]
                new_active.append({'id': t['id'], 'x': x, 'y': y,
                                   'r': r, 'missed': 0})
            else:
                t['missed'] += 1
                if t['missed'] >= self.lost_frames:
                    # 确认丢失 -> 转为幽灵记忆 (保留原 ID)
                    self.ghosts.append({'id': t['id'], 'x': t['x'],
                                        'y': t['y'], 'r': t['r'], 'age': 0})
                else:
                    # 还在容忍期内, 保留轨迹(位置沿用上帧)
                    new_active.append(t)

        # ---- 3) 处理未匹配的检测点 (新出现的目标) ----
        # 先收集所有未匹配的检测点
        unmatched_dets = []
        for j, d in enumerate(dets):
            if matched_det[j] == -1:
                unmatched_dets.append((j, d))

        # 如果有未匹配的检测点，按从左到右排序（按x坐标）
        if unmatched_dets:
            # 按x坐标从小到大排序（从左到右）
            unmatched_dets.sort(key=lambda item: item[1][0])
            
            # 获取已使用的ID
            used = {t['id'] for t in new_active}
            
            for j, d in unmatched_dets:
                # 3a) 尝试按位置收回幽灵记忆 (恢复原 ID)
                best_ghost = None
                best_dist = None
                for g in self.ghosts:
                    gd = math.hypot(g['x'] - d[0], g['y'] - d[1])
                    if gd < self.match_dist and (best_dist is None or gd < best_dist):
                        best_dist = gd
                        best_ghost = g
                if best_ghost is not None:
                    self.ghosts.remove(best_ghost)
                    new_active.append({'id': best_ghost['id'],
                                       'x': d[0], 'y': d[1], 'r': d[2],
                                       'missed': 0})
                    # 更新已使用ID集合
                    used.add(best_ghost['id'])
                    continue

                # 3b) 全新目标 -> 分配最小的空闲ID
                free_ids = [i for i in range(1, self.max_id + 1) if i not in used]
                if free_ids:
                    new_id = min(free_ids)
                    new_active.append({'id': new_id, 'x': d[0], 'y': d[1],
                                       'r': d[2], 'missed': 0})
                    used.add(new_id)

        # ---- 3.5) 强制刷新：如果检测到3个圆环，从左到右重新分配ID为1,2,3 ----
        if len(dets) == 3:
            # 按x坐标排序所有检测点
            sorted_dets = sorted(dets, key=lambda d: d[0])
            
            # 重新分配ID：从左到右为1, 2, 3
            new_active = []
            for idx, d in enumerate(sorted_dets):
                new_id = idx + 1
                new_active.append({'id': new_id, 'x': d[0], 'y': d[1],
                                   'r': d[2], 'missed': 0})
            
            # 清空幽灵记忆（因为三个圆环都出现了，不再需要幽灵记忆）
            self.ghosts = []

        # ---- 4) 幽灵老化, 超时释放 ----
        kept_ghosts = []
        for g in self.ghosts:
            g['age'] += 1
            if g['age'] < self.ghost_frames:
                kept_ghosts.append(g)
        self.ghosts = kept_ghosts

        self.active = new_active
        return [{'id': t['id'], 'x': t['x'], 'y': t['y'], 'r': t['r']}
                for t in self.active]

    def get_id_status(self):
        """返回每个 ID 的可见状态"""
        visible_ids = {t['id'] for t in self.active}
        return {i: (i in visible_ids) for i in range(1, self.max_id + 1)}


# ============================================================
#  绘制
# ============================================================

ID_COLORS = {
    1: (0, 0, 255),     # 红
    2: (0, 255, 0),     # 绿
    3: (255, 0, 0),     # 蓝
}


def draw_tracks(frame, tracks, tracker):
    """在帧上绘制每个圆环的稳定索引号 (1/2/3)"""
    
    # 状态栏
    status_text = 'Fixed ID Tracking (1/2/3 independent)'
    cv2.putText(frame, status_text, (10, 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

    # 显示每个ID的可见状态
    id_status = tracker.get_id_status()
    legend_parts = []
    for i in range(1, tracker.max_id + 1):
        status = '●' if id_status[i] else '○'
        color = ID_COLORS[i]
        legend_parts.append(f"{i}:{status}")
    legend = '  '.join(legend_parts)
    cv2.putText(frame, legend, (10, 44),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    # 绘制每个轨迹
    for t in tracks:
        ix, iy = int(t['x']), int(t['y'])
        r = int(t['r'])
        color = ID_COLORS.get(t['id'], (255, 255, 255))

        # 外圆
        cv2.circle(frame, (ix, iy), max(r, 10), color, 2)
        # 十字准星
        cv2.line(frame, (ix - 15, iy), (ix + 15, iy), color, 1)
        cv2.line(frame, (ix, iy - 15), (ix, iy + 15), color, 1)

        # ID 徽标 (大号突出显示)
        cv2.circle(frame, (ix, iy), 22, (30, 30, 30), -1)
        cv2.circle(frame, (ix, iy), 22, color, 2)
        cv2.putText(frame, str(t['id']), (ix - 11, iy + 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, color, 3)

    return frame


def extract_detections(result):
    """从 RingDetector 结果中提取本帧的圆心列表 [(x,y,r), ...]"""
    dets = []
    if len(result.get('centers_3', [])) == 3:
        for x, y in result['centers_3']:
            dets.append((x, y, result['radius']))
    elif len(result.get('centers_2', [])) == 2:
        for x, y in result['centers_2']:
            dets.append((x, y, result['radius']))
    elif result['detected']:
        dets.append((result['center_x'], result['center_y'],
                     result['radius']))
    return dets


# ============================================================
#  主函数 - 摄像头实时检测
# ============================================================

def build_detector(w, h):
    config = {
        'center_x': w // 2,
        'center_y': h // 2,
        'min_radius': 10,
        'max_radius': 180,
        'hough_param1': 100.0,
        'hough_param2': 0.75,
        'min_dist': 25,
        'stability_frames': 8,
        'stability_threshold': 5.0,
        'color_detect': True,
        'black_thresh': 60,
        'min_group_circles': 2,
    }
    return RingDetector(config)


def main():
    parser = argparse.ArgumentParser(description='三环稳定索引跟踪 - 固定ID 1/2/3')
    parser.add_argument('--cam', type=int, default=1,
                        help='摄像头索引 (默认: 0)')
    parser.add_argument('-o', '--output', default=None, 
                        help='输出视频保存路径 (可选)')
    parser.add_argument('--width', type=int, default=640,
                        help='画面宽度 (默认: 640)')
    parser.add_argument('--height', type=int, default=480,
                        help='画面高度 (默认: 480)')
    parser.add_argument('--match-dist', type=float, default=90.0,
                        help='匹配距离阈值 (默认: 90)')
    parser.add_argument('--lost-frames', type=int, default=8,
                        help='丢失容忍帧数 (默认: 8)')
    parser.add_argument('--ghost-frames', type=int, default=30,
                        help='幽灵记忆帧数 (默认: 30)')
    args = parser.parse_args()

    # 打开摄像头
    cap = cv2.VideoCapture(args.cam)
    if not cap.isOpened():
        print(f'错误: 无法打开摄像头 {args.cam}')
        sys.exit(1)
    
    # 设置分辨率
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f'摄像头已打开: {args.cam}, 分辨率: {w}x{h}')

    # 初始化检测器和跟踪器
    detector = build_detector(w, h)
    tracker = RingTracker(
        max_id=3,
        match_dist=args.match_dist,
        lost_frames=args.lost_frames,
        ghost_frames=args.ghost_frames
    )

    # 输出视频
    writer = None
    if args.output:
        writer = cv2.VideoWriter(args.output,
                                 cv2.VideoWriter_fourcc(*'MJPG'), 30,
                                 (w, h))
        print(f'视频保存到: {args.output}')

    # FPS 统计
    fps_counter = 0
    fps_timer = time.time()
    fps_display = 0.0

    print('\n' + '='*50)
    print('固定ID跟踪模式:')
    print('  检测到3个圆环时强制从左到右为 1, 2, 3')
    print('  1号消失 → 显示 [2, 3]')
    print('  3号消失 → 显示 [1, 2]')
    print('  2号消失 → 显示 [1, 3]')
    print('  消失后重现 → 恢复原编号')
    print('='*50)
    print('\n按键说明:')
    print('  q  - 退出')
    print('  s  - 保存当前帧截图')
    print('  r  - 重置跟踪器')
    print('='*50 + '\n')

    while True:
        ret, frame = cap.read()
        if not ret:
            print('摄像头读取失败')
            break

        # 检测
        result = detector.process_frame(frame)
        dets = extract_detections(result)

        # 跟踪
        tracks = tracker.update(dets)

        # 绘制
        draw_tracks(frame, tracks, tracker)

        # FPS
        fps_counter += 1
        elapsed = time.time() - fps_timer
        if elapsed >= 1.0:
            fps_display = fps_counter / elapsed
            fps_counter = 0
            fps_timer = time.time()
        cv2.putText(frame, f'{fps_display:.0f} FPS', (w - 100, h - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (150, 150, 150), 1)

        # 显示可见ID
        visible_ids = [str(t['id']) for t in sorted(tracks, key=lambda t: t['id'])]
        status_str = f'Visible IDs: [{" ".join(visible_ids) if visible_ids else "none"}]'
        cv2.putText(frame, status_str, (10, h - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

        # 保存视频
        if writer is not None:
            writer.write(frame)

        # 显示
        cv2.imshow('Fixed ID Tracking (1/2/3)', frame)
        key = cv2.waitKey(1) & 0xFF
        
        if key == ord('q'):
            break
        elif key == ord('s'):
            ts = time.strftime('%Y%m%d_%H%M%S')
            path = os.path.join(SCRIPT_DIR, f'track_snapshot_{ts}.png')
            cv2.imwrite(path, frame)
            print(f'截图已保存: {path}')
        elif key == ord('r'):
            tracker.reset()
            print('跟踪器已重置')

    # 清理
    if writer is not None:
        writer.release()
    cap.release()
    cv2.destroyAllWindows()
    print('\n程序已退出')


if __name__ == '__main__':
    main()