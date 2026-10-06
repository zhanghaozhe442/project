#!/usr/bin/env python3
"""
转盘停止检测器

原理: 连续两帧做差 → 计算运动像素占比 → 连续N帧低于阈值 → 判定停止

用法:
  monitor = TurntableMonitor()
  while True:
      ret, frame = cap.read()
      stopped = monitor.update(frame)
      if stopped:
          # 转盘已停，可以抓取
"""

import cv2
import numpy as np
import time


class TurntableMonitor:
    """转盘运动/停止检测"""

    def __init__(self, config=None):
        cfg = config or {}

        # 帧差阈值 (像素值差异 > 这个才算"动了")
        self.diff_threshold = cfg.get('diff_threshold', 18)#12

        # 运动像素占比阈值 (低于此值 = 认为没动)
        self.motion_ratio_threshold = cfg.get('motion_ratio_threshold', 0.006)#0.006

        # 连续稳定帧数 (连续N帧都低于阈值才判定停止)
        self.stable_frames_required = cfg.get('stable_frames_required', 10)

        # 间隔基准帧差分: 每N帧刷新一次基准图。相邻两帧只差几个像素,
        # 对低速/纯色均匀物块很难测出; 与N帧前的基准图做差可放大位移。
        self.ref_interval = cfg.get('ref_interval_frames', 8)

        # 停止后额外等待时间 (秒) - 等转盘完全静止
        self.settle_delay = cfg.get('settle_delay', 0.3)

        # 兜底超时 (秒): 若一直未观察到运动(到达已停/画面冻结)且从未settle,
        # 超过此时间强制settle, 防止任务卡死
        self.force_settle_timeout = cfg.get('force_settle_timeout', 20.0)

        # ROI (只看转盘区域，忽略背景)
        # [x, y, w, h] 或 None(全图)
        self.roi = cfg.get('roi', None)

        # 内部状态
        self._prev_gray = None
        self._ref_gray = None       # 间隔基准帧 (比 prev 旧一些, 放大位移)
        self._ref_counter = 0
        self._stable_count = 0
        self._is_stopped = False
        self._stop_time = None
        self._settled = False
        self._motion_ratio = 1.0  # 当前运动比例
        self._has_moved = False   # 本轮检测中是否观察到过运动 (1→0下降沿才settle)
        self._start_time = None   # 本轮检测开始时间 (用于兜底超时)

    def reset(self):
        """重置状态 (新一轮检测)"""
        self._prev_gray = None
        self._ref_gray = None
        self._ref_counter = 0
        self._stable_count = 0
        self._is_stopped = False
        self._stop_time = None
        self._settled = False
        self._motion_ratio = 1.0
        self._has_moved = False
        self._start_time = None

    def update(self, frame):
        """
        输入一帧，更新转盘状态

        :param frame: BGR图像
        :return: bool - True=转盘已停稳, False=还在转
        """
        # 转灰度
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # ROI裁切
        if self.roi:
            rx, ry, rw, rh = self.roi
            gray = gray[ry:ry+rh, rx:rx+rw]

        # 高斯模糊降噪 (核太大易抹掉低速转动的小位移)
        gray = cv2.GaussianBlur(gray, (3, 3), 0)

        if self._prev_gray is None:
            if self._start_time is None:
                self._start_time = time.time()
            self._prev_gray = gray
            self._ref_gray = gray
            self._ref_counter = 0
            return False

        # 相邻帧差 (捕捉快速运动)
        diff = cv2.absdiff(self._prev_gray, gray)
        _, diff_bin = cv2.threshold(diff, self.diff_threshold, 255,
                                    cv2.THRESH_BINARY)

        # 间隔帧差: 基准图周期性刷新 (滞后若干帧), 放大低速/纯色物块位移
        ratio_ref = 0.0
        if self._ref_gray is not None:
            diff_ref = cv2.absdiff(self._ref_gray, gray)
            _, diff_ref_bin = cv2.threshold(
                diff_ref, self.diff_threshold, 255, cv2.THRESH_BINARY)
            total = diff_ref_bin.shape[0] * diff_ref_bin.shape[1]
            ratio_ref = (cv2.countNonZero(diff_ref_bin) / total
                         if total > 0 else 0)

        # 计算运动像素占比 (两种差取较大者, 鲁棒)
        total_pixels = diff_bin.shape[0] * diff_bin.shape[1]
        ratio_prev = (cv2.countNonZero(diff_bin) / total_pixels
                      if total_pixels > 0 else 0)
        self._motion_ratio = max(ratio_prev, ratio_ref)

        # 周期性刷新基准图 (滞后 ref_interval 帧)
        self._prev_gray = gray
        self._ref_counter += 1
        if self._ref_counter >= self.ref_interval:
            self._ref_gray = gray
            self._ref_counter = 0

        # 判定
        if self._motion_ratio < self.motion_ratio_threshold:
            self._stable_count += 1
        else:
            self._has_moved = True
            self._stable_count = 0
            self._is_stopped = False
            self._stop_time = None
            self._settled = False

        # 连续稳定帧达标 → 标记停止
        if self._stable_count >= self.stable_frames_required:
            if not self._is_stopped:
                self._is_stopped = True
                self._stop_time = time.time()
                self._settled = False

            # 停止后还要等settle_delay秒才算"停稳";
            # 只有由动到静(1→0, 之前动过)才置settled, 一直没动过不判
            if not self._settled and self._stop_time:
                if self._has_moved:
                    if time.time() - self._stop_time >= self.settle_delay:
                        self._settled = True
                elif (self._start_time and
                        time.time() - self._start_time >= self.force_settle_timeout):
                    # 从未观察到运动(到达已停/画面冻结) → 兜底超时强制settle
                    self._settled = True

        return self._settled

    @property
    def is_stopped(self):
        """转盘是否已完全停稳"""
        return self._settled

    @property
    def is_stopping(self):
        """转盘是否在减速中 (已停但还没过settle_delay)"""
        return self._is_stopped and not self._settled

    @property
    def motion_ratio(self):
        """当前运动像素占比 (0=完全静止, 1=全画面在动)"""
        return self._motion_ratio

    def draw_overlay(self, frame, show_debug=True):
        """
        在图像上绘制转盘状态信息
        """
        if not show_debug:
            return

        if self._settled:
            status = "STOPPED"
            color = (0, 255, 0)
        elif self._is_stopped:
            status = "SETTLING..."
            color = (0, 255, 255)
        elif self._stable_count > 0:
            status = f"DECELERATING ({self._stable_count}/{self.stable_frames_required})"
            color = (0, 200, 255)
        else:
            status = "ROTATING"
            color = (0, 0, 255)

        cv2.putText(frame, f"Turntable: {status}", (10, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

        # 运动比例条
        bar_x, bar_y, bar_w, bar_h = 10, 35, 200, 12
        cv2.rectangle(frame, (bar_x, bar_y), (bar_x + bar_w, bar_y + bar_h),
                      (100, 100, 100), 1)
        fill_w = int(bar_w * min(self._motion_ratio, 1.0))
        cv2.rectangle(frame, (bar_x, bar_y), (bar_x + fill_w, bar_y + bar_h),
                      color, -1)
        cv2.putText(frame, f"{self._motion_ratio:.3f}",
                    (bar_x + bar_w + 5, bar_y + bar_h),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (200, 200, 200), 1)

        if self.roi:
            rx, ry, rw, rh = self.roi
            cv2.rectangle(frame, (rx, ry), (rx + rw, ry + rh), (100, 100, 100), 1)
