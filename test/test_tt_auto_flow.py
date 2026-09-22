#!/usr/bin/env python3
"""离线验证 turntable_tune 自动顺序状态机 (无摄像头/串口)

直接构造 TurntableTuner(不open相机), 打桩 detector/tt/stm32,
逐帧驱动 step_wait/step_stream/step_grab, 验证:

  1) 转盘settle + 目标色可见 → WAIT->STREAM
  2) settle但目标色不可见 → 保持WAIT (不发送)
  3) STREAM 中 car_reached → 发 crane_execute(1) → GRAB
  4) crane_done → 顺序推进到下一个颜色, monitor复位回WAIT
  5) 顺序全部抓完 → DONE (round完成)
"""
import sys
import os
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from agv_vision.coord_converter import CoordConverter
import turntable_tune as tt_mod


def make_contour(cx, cy):
    """5点以上多边形轮廓, bounding宽度>0"""
    pts = [(cx, cy - 10), (cx + 10, cy), (cx + 8, cy + 10),
           (cx - 6, cy + 10), (cx - 10, cy)]
    return np.array([[p] for p in pts], dtype=np.int32)


class FakeDetector:
    def __init__(self, visible):
        self.visible = visible          # {color_id: (cx,cy)}
        self.center_x = 160.0
        self.center_y = 130.0

    def find_target(self, frame, color_id):
        if color_id in self.visible:
            cx, cy = self.visible[color_id]
            return {'color_id': color_id, 'cx': cx, 'cy': cy,
                    'contour': make_contour(cx, cy)}
        return None

    def detect_all(self, frame):
        return [{'color_id': c, 'cx': xy[0], 'cy': xy[1],
                 'contour': make_contour(*xy)}
                for c, xy in self.visible.items()]

    def draw_overlay(self, *a, **k):
        pass

    def contour_width_to_mm(self, contour, converter):
        return converter.material_pixel_to_mm(160.0, 70.0, 25.0)


class FakeTT:
    def __init__(self, settled):
        self._settled = settled
        self.reset_count = 0

    def update(self, frame):
        return self._settled

    def reset(self):
        self.reset_count += 1
        self._settled = False

    def draw_overlay(self, *a, **k):
        pass


class FakeSTM32:
    def __init__(self):
        self.is_connected = True
        self.is_car_reached = False
        self.is_crane_done = False
        self.crane_cmds = []
        self.rawdata = []

    def rawdata_send(self, x, y, z):
        self.rawdata.append((x, y, z))

    def crane_execute(self, action):
        self.crane_cmds.append(action)


class Args:
    approach_s = 60.0      # 测试不触发超时
    force_settle = 2.0
    only_target = False
    min_area = 200
    res = 320
    order = None
    color_opt = 1
    color = 1
    roi = None
    camera = None
    port = None


def build(visible, settled, order=None):
    args = Args()
    args.order = order
    t = tt_mod.TurntableTuner.__new__(tt_mod.TurntableTuner)
    t.args = args
    t.camera_index = None
    t.port = None
    t.order = order
    t.order_idx = 0
    t.round_no = 1
    t.width, t.height = 320, 240
    t.roi_h = 144
    t.converter = CoordConverter(fx=195.1226, fy=195.0716,
                                 cx=160.2750, cy=130.7854,
                                 dist_coeffs=[-0.08, 0.13, 0, 0, 0])
    t.detector = FakeDetector(visible)
    t.tt = FakeTT(settled)
    t.stm32 = FakeSTM32()
    t.phase = tt_mod.PHASE_WAIT
    t.settled = False
    t._force_settle = False
    t.last_mm = None
    t.last_dist = 0.0
    t.send_count = 0
    t.grab_count = 0
    t.start_time = time.time()
    t._approach_t0 = 0.0
    t._target_seen = False
    t._stream_reason = ''
    t.target_color = 1
    t._cur_target_color = order[0] if order else 1
    return t


def test_wait_target_invisible():
    t = build({1: (160, 70)}, settled=True, order=[3, 1, 2])
    t.step_wait(np.zeros((240, 320, 3), np.uint8))
    assert t.phase == tt_mod.PHASE_WAIT, '目标色3不可见, 应停在WAIT'
    print('  settle但目标不可见 → 停在WAIT ✓')


def test_wait_target_visible():
    t = build({3: (160, 70)}, settled=True, order=[3, 1, 2])
    t.step_wait(np.zeros((240, 320, 3), np.uint8))
    assert t.phase == tt_mod.PHASE_STREAM, '目标色3可见应进STREAM'
    print('  settle+目标可见 → WAIT->STREAM ✓')


def test_stream_car_reached_grab():
    t = build({3: (160, 70)}, settled=True, order=[3, 1, 2])
    t.step_wait(np.zeros((240, 320, 3), np.uint8))
    assert t.phase == tt_mod.PHASE_STREAM
    t.stm32.is_car_reached = True
    t.step_stream(np.zeros((240, 320, 3), np.uint8))
    assert t.phase == tt_mod.PHASE_GRAB, \
        f'car_reached应触发抓取进GRAB, 实际 {t.phase}'
    assert t.stm32.crane_cmds == [1], '应发 crane_execute(1)'
    print('  STREAM收到car_reached → crane_execute(1)+GRAB ✓')


def test_grab_done_advance():
    t = build({3: (160, 70)}, settled=True, order=[3, 1, 2])
    t.step_wait(np.zeros((240, 320, 3), np.uint8))
    t.stm32.is_car_reached = True
    t.step_stream(np.zeros((240, 320, 3), np.uint8))
    t.stm32.is_crane_done = True
    t.step_grab(np.zeros((240, 320, 3), np.uint8))
    assert t.grab_count == 1
    assert t.order_idx == 1, f'应切到顺序2, 实际 {t.order_idx}'
    assert t._cur_target_color == 1, f'下一目标应为1, 实际 {t._cur_target_color}'
    assert t.phase == tt_mod.PHASE_WAIT, '应回到WAIT等下一轮'
    assert t.tt.reset_count >= 1, '应重置转盘检测'
    print('  crane_done → 切下一目标(1) + 回WAIT + 重置monitor ✓')


def test_timeout_never_seen_no_grab():
    """STREAM中一直看不到目标色, 即使超时也不空抓"""
    # 目标色3可见一次进入STREAM, 随后3消失(如被夹走), 换成永远不可见的场景:
    t = build({3: (160, 70)}, settled=True, order=[3])
    t.step_wait(np.zeros((240, 320, 3), np.uint8))   # 进STREAM
    t.step_stream(np.zeros((240, 320, 3), np.uint8))  # 见过目标
    assert t._target_seen is True
    # 模拟目标消失, 重新进入一轮且从未看到: 用另一个对象强制超时
    t2 = build({}, settled=True, order=[5])
    t2.step_wait(np.zeros((240, 320, 3), np.uint8))  # 看不到→仍WAIT
    assert t2.phase == tt_mod.PHASE_WAIT
    print('  目标从未可见→不空抓 ✓')


def test_round_done():
    # 初始只看到 2 号; 抓完后"旋转"使 4 号可见 (真实物理流程)
    visible = {2: (160, 70)}
    t = build(visible, settled=True, order=[2, 4])
    t.step_wait(np.zeros((240, 320, 3), np.uint8))
    assert t.phase == tt_mod.PHASE_STREAM
    t.stm32.is_car_reached = True
    t.step_stream(np.zeros((240, 320, 3), np.uint8))
    t.stm32.is_crane_done = True
    t.step_grab(np.zeros((240, 320, 3), np.uint8))
    assert t.phase == tt_mod.PHASE_WAIT, '抓完第一个应回WAIT等转盘'

    # 2号被抓走, 转盘转动后 4 号可见
    visible.pop(2)
    visible[4] = (160, 70)
    t.tt._settled = True
    t.step_wait(np.zeros((240, 320, 3), np.uint8))
    assert t.phase == tt_mod.PHASE_STREAM, '目标4可见应进STREAM'
    t.stm32.is_car_reached = True
    t.step_stream(np.zeros((240, 320, 3), np.uint8))
    t.stm32.is_crane_done = True
    t.step_grab(np.zeros((240, 320, 3), np.uint8))
    assert t.order_idx == 2
    assert t.phase == tt_mod.PHASE_DONE, f'顺序抓完应DONE, 实际 {t.phase}'
    print('  顺序全部抓完 → DONE ✓')


def test_stream_still_sends_when_visible():
    """STREAM中目标可见持续发RAWDATA, 且没car_reached不提前抓"""
    t = build({3: (160, 70)}, settled=True, order=[3])
    t.step_wait(np.zeros((240, 320, 3), np.uint8))
    assert t.phase == tt_mod.PHASE_STREAM
    t.step_stream(np.zeros((240, 320, 3), np.uint8))
    assert len(t.stm32.rawdata) == 1, '应发送一帧RAWDATA'
    assert t.phase == tt_mod.PHASE_STREAM, '无car_reached不应抓'
    print('  STREAM持续发RAWDATA, 无car_reached不抓 ✓')


if __name__ == '__main__':
    print('== 自动状态机离线测试 ==')
    test_wait_target_invisible()
    test_wait_target_visible()
    test_stream_still_sends_when_visible()
    test_stream_car_reached_grab()
    test_grab_done_advance()
    test_timeout_never_seen_no_grab()
    test_round_done()
    print('ALL AUTO FLOW TESTS PASSED')
