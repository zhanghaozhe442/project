#!/usr/bin/env python3
"""离线验证 turntable_tune 的 SELECT_RING 模式 (无摄像头/串口)

SELECT_RING模式 (--task "452+321"): 在转盘上"看到物块就抓",
按其颜色查环位映射 (4->3, 5->2, 2->1) 并发 SELECT_RING,
让车上转盘旋转到对应位置 (具体旋转由下位机控制)。

直接构造 TurntableTuner(不open相机), 打桩 detector/tt/stm32,
逐帧驱动 step_wait/step_approach/step_stream, 验证:

  1) settle + 可见物块4 → 发 SELECT_RING 3 → APPROACH; 旋转停稳后 → STREAM
  2) settle 但无物块 → 停在 WAIT, 不发 SELECT_RING
  3) 多个可见时选面积最大者, 按它的颜色发环位
  4) 已抓过的颜色不再选 (只挑剩余待抓颜色)
  5) SELECT_RING 后重新停稳但一个物块都看不到 → 回 WAIT, 不重复发环位
  6) 重新停稳后出现别的颜色 → 改用最新物块并重发它的环位
  7) crane_done → 移除该颜色, 回 WAIT; 下一块5 → SELECT_RING 2
  8) 任务码颜色全部抓完 → DONE; 按 n 重开一轮恢复完整顺序
"""
import sys
import os

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from agv_vision.coord_converter import CoordConverter
import turntable_tune as tt_mod

TASK = '452+321'          # colors=[4,5,2], positions=[3,2,1]
COLORS = [4, 5, 2]
POSITIONS = [3, 2, 1]
COLOR_TO_POS = {4: 3, 5: 2, 2: 1}


def make_contour(cx, cy):
    """5点以上多边形轮廓, bounding宽度>0"""
    pts = [(cx, cy - 10), (cx + 10, cy), (cx + 8, cy + 10),
           (cx - 6, cy + 10), (cx - 10, cy)]
    return np.array([[p] for p in pts], dtype=np.int32)


class FakeDetector:
    """visible: {color_id: (cx, cy, area)}"""

    def __init__(self, visible):
        self.visible = visible
        self.center_x = 160.0
        self.center_y = 130.0

    def detect_all(self, frame):
        return [{'color_id': c, 'color_name': '', 'cx': xy[0], 'cy': xy[1],
                 'area': xy[2], 'contour': make_contour(xy[0], xy[1])}
                for c, xy in self.visible.items()]

    def find_target(self, frame, color_id):
        if color_id in self.visible:
            cx, cy, area = self.visible[color_id]
            return {'color_id': color_id, 'cx': cx, 'cy': cy, 'area': area,
                    'contour': make_contour(cx, cy)}
        return None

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
    def __init__(self, connected=True):
        self.is_connected = connected
        self.is_car_reached = False
        self.is_crane_done = False
        self.select_rings = []
        self.crane_cmds = []
        self.rawdata = []

    def select_ring(self, ring_pos):
        self.select_rings.append(ring_pos)

    def rawdata_send(self, x, y, z):
        self.rawdata.append((x, y, z))

    def crane_execute(self, action):
        self.crane_cmds.append(action)


class Args:
    task = TASK
    order = None
    color_opt = 1
    res = 320
    min_area = 200
    only_target = False
    roi = None
    camera = None
    port = None
    force_settle = 2.0


def build(visible, settled=True, connected=True):
    args = Args()
    t = tt_mod.TurntableTuner.__new__(tt_mod.TurntableTuner)
    t.args = args
    t.camera_index = None
    t.port = None
    t.task = tt_mod.parse_task(TASK)
    assert t.task is not None
    t.select_ring_mode = True
    t.color_to_pos = dict(COLOR_TO_POS)
    t._full_order = list(COLORS)
    t.order = list(COLORS)               # 剩余待抓颜色
    t.order_idx = 0
    t.round_no = 1
    t.width, t.height = 320, 240
    t.roi_h = 144
    t.converter = CoordConverter(fx=195.1226, fy=195.0716,
                                 cx=160.2750, cy=130.7854,
                                 dist_coeffs=[-0.08, 0.13, 0, 0, 0])
    t.detector = FakeDetector(visible)
    t.tt = FakeTT(settled)
    t.stm32 = FakeSTM32(connected)
    t.phase = tt_mod.PHASE_WAIT
    t.settled = False
    t.last_mm = None
    t.last_dist = 0.0
    t.send_count = 0
    t.grab_count = 0
    t.select_ring_count = 0
    t.last_select_ring = 0
    t._stream_reason = ''
    t.target_color = 1
    t._cur_target_color = t.order[0]
    t.ros_pub = None
    return t


BLANK = np.zeros((240, 320, 3), np.uint8)


def drive_to_stream(t, visible):
    """settle→SELECT_RING→APPROACH→旋转停稳→STREAM 的完整驱动"""
    t.detector.visible = visible
    t.tt._settled = True
    t.step_wait(BLANK)
    t.tt._settled = True                 # 模拟旋转到位并重新停稳
    t.step_approach(BLANK)


def test_settle_visible_sends_mapped_ring():
    t = build({4: (160, 70, 300)})
    t.step_wait(BLANK)
    assert t.phase == tt_mod.PHASE_APPROACH, \
        f'SELECT_RING后应进APPROACH, 实际{t.phase}'
    assert t.stm32.select_rings == [3], \
        f'颜色4应发SELECT_RING 3, 实际{t.stm32.select_rings}'
    assert t._cur_target_color == 4
    assert t.last_select_ring == 3
    assert t.select_ring_count == 1

    # 旋转到位并重新停稳后 → STREAM (重新检测目标色)
    t.tt._settled = True
    t.step_approach(BLANK)
    assert t.phase == tt_mod.PHASE_STREAM, f'停稳后应进STREAM, 实际{t.phase}'
    print('  settle+可见4 → SELECT_RING 3 → APPROACH → STREAM ✓')


def test_no_block_stays_wait_no_send():
    t = build({})
    t.step_wait(BLANK)
    assert t.phase == tt_mod.PHASE_WAIT, '无物块应停在WAIT'
    assert t.stm32.select_rings == [], '无物块不应发SELECT_RING'
    print('  settle但无物块 → 停在WAIT且不发环位 ✓')


def test_pick_largest_area():
    # 4和5都可见, 5面积更大 → 应选5发环位2
    t = build({4: (100, 70, 200), 5: (160, 70, 900)})
    t.step_wait(BLANK)
    assert t.phase == tt_mod.PHASE_APPROACH
    assert t._cur_target_color == 5, f'应选面积最大的5, 实际{t._cur_target_color}'
    assert t.stm32.select_rings == [2], f'颜色5应发2, 实际{t.stm32.select_rings}'
    print('  多物块 → 选面积最大者按色发环位 ✓')


def test_already_grabbed_color_ignored():
    t = build({4: (160, 70, 300)})
    t.order = [5, 2]                     # 4已抓走
    t._cur_target_color = 5
    t.step_wait(BLANK)
    assert t.phase == tt_mod.PHASE_WAIT, '只剩已抓颜色可见应停在WAIT'
    assert t.stm32.select_rings == []
    print('  已抓颜色不再选 ✓')


def test_select_ring_target_missing_back_to_wait():
    # SELECT_RING 后重新停稳, 但目标色被转走 → 回 WAIT 重新选块, 不重复发环位
    t = build({4: (160, 70, 300)})
    t.step_wait(BLANK)
    assert t.phase == tt_mod.PHASE_APPROACH
    t.detector.visible = {}              # 旋转后目标不可见
    t.tt._settled = True
    t.step_approach(BLANK)
    assert t.phase == tt_mod.PHASE_WAIT, f'应回WAIT, 实际{t.phase}'
    assert t.stm32.select_rings == [3], \
        f'不应重复发环位, 实际{t.stm32.select_rings}'
    print('  SELECT_RING后目标不可见 → 回WAIT且不重发环位 ✓')


def test_approach_switches_to_latest_block():
    # 重新停稳后出现别的颜色 → 改用最新物块, 重发它的环位, 再等停稳
    t = build({4: (160, 70, 300)})
    t.step_wait(BLANK)
    assert t.phase == tt_mod.PHASE_APPROACH
    assert t.stm32.select_rings == [3]

    t.detector.visible = {5: (160, 70, 400)}   # 4被转走, 5最新可见
    t.tt._settled = True
    t.step_approach(BLANK)
    assert t.phase == tt_mod.PHASE_APPROACH, '换色后应继续等停稳'
    assert t.stm32.select_rings == [3, 2], \
        f'5应重发环位2, 实际{t.stm32.select_rings}'
    assert t._cur_target_color == 5

    t.tt._settled = True
    t.step_approach(BLANK)                     # 5仍最新 → STREAM
    assert t.phase == tt_mod.PHASE_STREAM
    print('  停稳后换新物块 → 重发环位 → STREAM ✓')


def test_stream_binds_select_ring_and_rawdata():
    # STREAM每帧同时发 SELECT_RING + RAWDATA; 目标丢失用最近坐标续发
    t = build({4: (160, 70, 300)})
    drive_to_stream(t, {4: (160, 70, 300)})

    n_ring = len(t.stm32.select_rings)
    n_raw = len(t.stm32.rawdata)
    t.step_stream(BLANK)
    assert len(t.stm32.select_rings) == n_ring + 1, '每帧应发SELECT_RING'
    assert len(t.stm32.rawdata) == n_raw + 1, '每帧应发RAWDATA'
    last = t.stm32.rawdata[-1]

    t.detector.visible = {}              # 目标短暂丢失
    t.step_stream(BLANK)
    assert len(t.stm32.select_rings) == n_ring + 2, '丢失时仍应发SELECT_RING'
    assert t.stm32.rawdata[-1] == last, '丢失应用最近坐标续发'
    print('  STREAM每帧绑定发SELECT_RING+RAWDATA, 丢失用最近坐标 ✓')


def test_grab_done_removes_and_next():
    t = build({4: (160, 70, 300)})
    drive_to_stream(t, {4: (160, 70, 300)})
    assert t.phase == tt_mod.PHASE_STREAM
    t.stm32.is_crane_done = True
    t.step_stream(BLANK)
    assert t.grab_count == 1
    assert t.order == [5, 2], f'4应被移除, 实际{t.order}'
    assert t.phase == tt_mod.PHASE_WAIT, '应回WAIT等下一轮停稳'
    assert t.tt.reset_count >= 1

    # 下一块5可见 → SELECT_RING 2 → APPROACH → STREAM
    t.detector.visible = {5: (160, 70, 400)}
    t.tt._settled = True
    t.step_wait(BLANK)
    assert t.phase == tt_mod.PHASE_APPROACH
    assert t.stm32.select_rings[-1] == 2, \
        f'5应发环位2, 实际{t.stm32.select_rings}'
    assert t._cur_target_color == 5
    t.tt._settled = True
    t.step_approach(BLANK)
    assert t.phase == tt_mod.PHASE_STREAM
    print('  crane_done → 移除4, 下一块5发环位2 ✓')


def test_all_grabbed_done_and_restart():
    t = build({4: (160, 70, 300)})
    for color in COLORS:
        drive_to_stream(t, {color: (160, 70, 300)})
        t.stm32.is_crane_done = True
        t.step_stream(BLANK)
    assert t.phase == tt_mod.PHASE_DONE, f'应DONE, 实际{t.phase}'
    assert t.order == []
    # STREAM每帧都发环位, 去重相邻重复后应恰好是 [3,2,1]
    rings = [r for i, r in enumerate(t.stm32.select_rings)
             if i == 0 or r != t.stm32.select_rings[i - 1]]
    assert rings == [3, 2, 1], \
        f'按颜色发环位应为[3,2,1], 实际{rings}'

    t.start_next_round()
    assert t.order == COLORS, f'重开一轮应恢复完整顺序, 实际{t.order}'
    assert t.phase == tt_mod.PHASE_WAIT
    assert t.round_no == 2
    print('  全部抓完 → DONE; 重开一轮恢复顺序 ✓')


if __name__ == '__main__':
    print('== SELECT_RING 模式离线测试 ==')
    test_settle_visible_sends_mapped_ring()
    test_no_block_stays_wait_no_send()
    test_pick_largest_area()
    test_already_grabbed_color_ignored()
    test_select_ring_target_missing_back_to_wait()
    test_approach_switches_to_latest_block()
    test_stream_binds_select_ring_and_rawdata()
    test_grab_done_removes_and_next()
    test_all_grabbed_done_and_restart()
    print('ALL SELECT_RING TESTS PASSED')
