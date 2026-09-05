#!/usr/bin/env python3
"""
转盘停稳检测 + RAWDATA 坐标发送测试脚本

流程:
  1) WAIT_TT  : TurntableMonitor 帧差检测转盘停稳 (只统计画面上 3/5 区域)
  2) STREAM    : 停稳后每帧检测物料, 像素->mm 换算后持续发送
                 RAWDATA(0x33) (x,y,z) 给 STM32 (与 material_serial 相同的帧,
                 下位机能收到), 纯数据流持续微调

检测范围与 material_serial 一致: 只保留画面上方 3/5 作为 ROI,
忽略下方 (防止背景/车身干扰转盘停稳判定和物料检测)。

用法:
  python turntable_tune.py                     # 摄像头自动, 目标色=1红
  python turntable_tune.py 3                   # 指定摄像头
  python turntable_tune.py 3 /dev/ttyUSB0 1    # 摄像头+串口+目标颜色

常用选项:
  --res 320|640    分辨率 (默认320, 自动选对应相机内参)
  --min-area N     物料轮廓最小面积 (默认800)
  --only-target    只发送目标颜色物料的坐标 (默认发所有可见物料)
  --roi "x y w h"  转盘停稳检测ROI (默认画面上方3/5)

按键:
  1-6      切换目标颜色 (高亮)
  r        重置转盘检测, 回到 WAIT_TT (抓完一个后等转盘再停)
  空格     强制标记转盘已停稳
  g        手动发送塔吊抓取指令 (0x44 action=1)
  s        截图   q 退出
"""

import argparse
import os
import sys
import time

import cv2

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
if PROJECT_DIR not in sys.path:
    sys.path.insert(0, PROJECT_DIR)

from agv_vision.turntable_monitor import TurntableMonitor
from agv_vision.material_detector import MaterialDetector, COLOR_NAMES
from agv_vision.coord_converter import CoordConverter
from agv_vision.serial_protocol import STM32Protocol

from material_serial import (
    open_camera,
    set_camera_resolution,
    list_video_indices,
    clamp_int16,
)

# 相机内参预设 (与 task_manager_node / material_serial 保持一致)
INTRINSICS = {
    640: dict(fx=746.69, fy=748.16, cx=329.57, cy=249.59,
              dist=[-0.103, 0.165, 0.0, 0.0, 0.0]),
    320: dict(fx=195.1226, fy=195.0716, cx=160.2750, cy=130.7854,
              dist=[-0.08, 0.13, 0.0, 0.0, 0.0]),
}

COLOR_BGR = {
    1: (0, 0, 255),
    2: (0, 255, 255),
    3: (255, 0, 0),
    4: (0, 255, 0),
    5: (50, 50, 50),
    6: (255, 200, 0),
}

ROI_RATIO = 3 / 5          # 保留画面上方 3/5

# 阶段名 (与源码状态对应)
PHASE_WAIT = 'wait_turntable'      # STATE_B1_WAIT_TT
PHASE_STREAM = 'stream'            # 停稳后持续发 RAWDATA 坐标


def parse_args(argv):
    p = argparse.ArgumentParser(description='转盘停稳检测+RAWDATA坐标发送')
    p.add_argument('camera', nargs='?', type=int, default=None,
                   help='摄像头索引 (默认自动)')
    p.add_argument('port', nargs='?', default=None,
                   help='串口设备, 如 /dev/ttyUSB0')
    p.add_argument('color', nargs='?', type=int, default=None,
                   help='目标颜色编号 1-6')
    p.add_argument('--color', dest='color_opt', type=int, default=1,
                   help='目标颜色编号 (默认1=红)')
    p.add_argument('--res', type=int, choices=(320, 240), default=320)
    p.add_argument('--min-area', type=int, default=None,
                   help='物料轮廓最小面积 (默认: 320=200, 640=800)')
    p.add_argument('--only-target', action='store_true',
                   help='只发送目标颜色物料坐标 (默认发所有可见物料)')
    p.add_argument('--roi', type=int, nargs=4, default=None,
                   help='转盘停稳检测ROI "x y w h" (默认画面上方3/5)')
    args = p.parse_args(argv)
    if args.color is not None:
        args.color_opt = args.color
    if args.color_opt not in COLOR_NAMES:
        print(f'⚠️  无效颜色编号: {args.color_opt}, 使用 1(red)')
        args.color_opt = 1
    if args.min_area is None:
        args.min_area = 200 if args.res == 320 else 800
    return args


class TurntableTuner:
    """转盘停稳检测 + RAWDATA坐标发送 (USB摄像头直连 + 串口直连)"""

    def __init__(self, args):
        self.args = args
        self.camera_index = args.camera
        self.port = args.port or '/dev/ttyUSB1'
        self.target_color = args.color_opt

        # 摄像头 + 分辨率
        self.cap, self.cam_idx = open_camera(self.camera_index)
        if self.cap is None:
            raise SystemExit(
                f'❌ 找不到能出图的摄像头, 可用: /dev/video{list_video_indices()}'
            )
        self.width, self.height = set_camera_resolution(
            self.cap, args.res, int(args.res * 0.75)
        )

        # 上 3/5 ROI (检测 + 转盘停稳统计都用同一区域)
        self.roi_h = int(self.height * ROI_RATIO)
        self.detect_roi = [0, 0, self.width, self.roi_h]

        # 检测器 (准心=ROI中心, 只检测上3/5)
        self.detector = MaterialDetector(config={
            'center_x': self.width // 2,
            'center_y': self.roi_h // 2,
            'roi': self.detect_roi,
            'min_area': args.min_area,
        })

        # 像素->mm (按分辨率选内参)
        k = INTRINSICS.get(self.width) or INTRINSICS[640]
        self.converter = CoordConverter(
            fx=k['fx'], fy=k['fy'], cx=k['cx'], cy=k['cy'],
            dist_coeffs=k['dist'], material_diameter_mm=50.0,
        )

        # 转盘停稳检测器 (默认统计上3/5区域)
        self.tt = TurntableMonitor(config={
            'stable_frames_required': 10,
            'settle_delay': 0.3,
            'roi': list(args.roi) if args.roi else self.detect_roi,
        })

        # 串口
        self.stm32 = STM32Protocol(port=self.port, baud=115200)
        if self.stm32.connect():
            print(f'✅ 串口已连接: {self.port}')
        else:
            print(f'⚠️  串口连接失败: {self.port} (仅显示, 不发串口)')

        # 阶段状态
        self.phase = PHASE_WAIT
        self.settled = False          # 转盘是否已停稳
        self._force_settle = False    # 空格强制: 等 monitor 内部也确认停稳后解除
        self.last_mm = None
        self.last_dist = 0.0
        self.send_count = 0
        self.start_time = time.time()

    # ---------------- 发送 ----------------

    def _send_rawdata(self, x, y, z):
        """发送 RAWDATA(0x33) 三维坐标帧 (与 material_serial 一致, 下位机可收)"""
        if not self.stm32.is_connected:
            return
        self.stm32.rawdata_send(clamp_int16(x), clamp_int16(y),
                                clamp_int16(z))
        self.send_count += 1

    # ---------------- 视觉 ----------------

    def _mat_xyz(self, contour):
        """轮廓 -> (x,y,z) mm (水平像素宽度估深度, 同 material_serial)"""
        if contour is None or len(contour) < 5:
            return None
        return self.detector.contour_width_to_mm(contour, self.converter)

    # ---------------- 各阶段 ----------------

    def step_wait(self, frame):
        """WAIT_TT: 等转盘停稳 (转盘重新转动时会自动回到本阶段)"""
        stopped = self.tt.update(frame)
        if stopped:
            self.settled = True
            self.phase = PHASE_STREAM
            print('✅ 转盘已停稳, 开始持续发送物料坐标 (RAWDATA)')

    def step_stream(self, frame):
        """STREAM: 每帧检测物料并持续发 RAWDATA 坐标 (纯数据流微调)

        持续给 TurntableMonitor 喂帧: 转盘真的停着就正常发送;
        一旦重新转动 (update 返回 False) 就自动回 WAIT 并停止发送,
        避免把仍在转动的转盘坐标发给下位机, 也避免屏幕状态永久冻结。
        """
        stopped = self.tt.update(frame)
        if not stopped:
            if self._force_settle:
                # 空格强制流: 等 monitor 内部也完成停稳判定后再发
                return
            self._back_to_wait()
            return
        self._force_settle = False

        mats = self.detector.detect_all(frame)
        if not mats:
            return

        # 选择要发送的物料
        if self.args.only_target:
            mats = [m for m in mats if m['color_id'] == self.target_color]
            if not mats:
                return

        # 逐块换算坐标并发送 (与 material_serial 相同的发送行为)
        for m in mats:
            xyz = self._mat_xyz(m['contour'])
            if xyz is None:
                continue
            x, y, z = xyz
            self._send_rawdata(x, y, z)
            self.last_mm = (x, y, z)
            self.last_dist = (x ** 2 + y ** 2) ** 0.5

    # ---------------- 绘制 ----------------

    def draw(self, frame):
        display = frame.copy()

        # ROI 分隔线 (上方3/5)
        # .line(discv2play, (0, self.roi_h), (self.width, self.roi_h),
        #          (0, 255, 255), 1)
        # cv2.putText(display, 'ROI 3/5', (8, self.roi_h - 8),
        #             cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

        # 转盘状态
        self.tt.draw_overlay(display)

        # 物料检测 + 坐标标注
        mats = self.detector.detect_all(frame)
        if mats:
            highlight = self.target_color if not self.args.only_target else None
            self.detector.draw_overlay(display, mats, highlight)
            self._draw_xyz_labels(display, mats)

        color_bgr = COLOR_BGR.get(self.target_color, (255, 255, 255))
        mode = 'target-only' if self.args.only_target else 'send-all'
        # cv2.putText(display,
        #             f'[{self.phase}] {mode} target: '
        #             f'{COLOR_NAMES[self.target_color]}({self.target_color})',
        #             (10, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
        #             color_bgr, 2)

        if self.settled:
            cv2.putText(display, 'TT: settled -> streaming', (10, 74),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        if self.last_mm is not None:
            cv2.putText(display,
                        f'last=({self.last_mm[0]:.0f},{self.last_mm[1]:.0f},'
                        f'{self.last_mm[2]:.0f})mm d={self.last_dist:.0f}mm',
                        (10, self.height - 24), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (0, 255, 255), 1)

        ser = 'serial:ON' if self.stm32.is_connected else 'serial:OFF'
        cv2.putText(display, f'{ser} sent={self.send_count}',
                    (self.width - 190, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
        return display

    def _draw_xyz_labels(self, display, materials):
        """在每个物料轮廓下方绘制 (x,y,z)mm 三维坐标"""
        for m in materials:
            xyz = self._mat_xyz(m['contour'])
            if xyz is None:
                continue
            x, y, z = xyz
            color_bgr = COLOR_BGR.get(m['color_id'], (255, 255, 255))
            xr, yr, _wr, hr = cv2.boundingRect(m['contour'])
            ty = min(self.height - 4, yr + hr + 16)
            cv2.putText(display, f'({x:.0f},{y:.0f},{z:.0f})mm',
                        (xr, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                        (0, 0, 0), 3)
            cv2.putText(display, f'({x:.0f},{y:.0f},{z:.0f})mm',
                        (xr, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                        color_bgr, 1)

    # ---------------- 主循环 ----------------

    def _back_to_wait(self):
        """转盘重新转动 -> 回到 WAIT_TT, 停止发送 (保留 monitor 基线)"""
        if self.phase != PHASE_WAIT:
            self.phase = PHASE_WAIT
            self.settled = False
            self._force_settle = False
            self.last_mm = None
            print('↺ 转盘重新转动, 回到 wait_turntable (停止发送)')

    def reset_wait(self):
        """回到 WAIT_TT (抓完一个后等转盘重新停稳)"""
        self.phase = PHASE_WAIT
        self.settled = False
        self._force_settle = False
        self.last_mm = None
        self.tt.reset()
        print('↺ 已重置, 回到 wait_turntable (等待转盘重新停稳)')

    def run(self):
        print(f'✅ 摄像头: {self.cam_idx} {self.width}x{self.height}')
        print(f'✅ ROI: 上方 {self.roi_h}px (3/5), '
              f'目标颜色: {COLOR_NAMES[self.target_color]}'
              f'({self.target_color})')
        print('等转盘停稳 -> 持续发送 RAWDATA 坐标, 按 q 退出')
        print('-' * 60)

        fail = 0
        while True:
            ret, frame = self.cap.read()
            if not ret:
                fail += 1
                if fail >= 5:
                    print('❌ 连续读取帧失败, 退出')
                    break
                continue
            fail = 0
	
            # 阶段分发 (对应 WAIT_TT / 停稳后发坐标)
            if self.phase == PHASE_WAIT:
                self.step_wait(frame)
            else:
                self.step_stream(frame)

            display = self.draw(frame)
            cv2.imshow('Turntable Wait -> RAWDATA stream', display)
		
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            elif key == ord('s'):
                path = os.path.join(
                    SCRIPT_DIR,
                    f'tt_snapshot_{time.strftime("%H%M%S")}.png')
                cv2.imwrite(path, display)
                print(f'✅ 截图已保存: {path}')
            elif key == ord('r'):
                self.reset_wait()
            elif key == ord(' '):
                if not self.settled:
                    self.settled = True
                    self.phase = PHASE_STREAM
                    self._force_settle = True
                    print('→ 强制标记转盘已停稳 (等待转盘确认静止后开始发送)')
            elif key == ord('g'):
                if self.stm32.is_connected:
                    print('🔄 手动发送塔吊抓取 (crane_execute 1)')
                    self.stm32.crane_execute(1)
            elif ord('1') <= key <= ord('6'):
                self.target_color = key - ord('0')
                print(f'🎯 切换目标颜色: '
                      f'{COLOR_NAMES[self.target_color]}'
                      f'({self.target_color})')

        self.cap.release()
        cv2.destroyAllWindows()
        self.stm32.disconnect()
        print('✅ 程序退出')


def main():
    args = parse_args(sys.argv[1:])
    try:
        TurntableTuner(args).run()
    except KeyboardInterrupt:
        print('\n✅ 程序退出')


if __name__ == '__main__':
    main()
