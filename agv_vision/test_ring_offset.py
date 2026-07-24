#!/usr/bin/env python3
"""
测试 ring_offset_callback 的选环逻辑

验证:
1. 三环模式(10元素) + target_ring=1/2/3 -> 选对应环偏移
2. 三环模式 + target_ring=0 -> 回退质心
3. 单环模式(4元素) -> 始终用质心
4. 目标环数据为NaN -> 回退质心
5. 全NaN -> _ring_offset=None
"""

import math


class MockMsg:
    def __init__(self, data):
        self.data = data


class FakeTaskManager:
    """提取 ring_offset_callback 核心逻辑的测试桩"""

    def __init__(self):
        self._ring_detect_enabled = True
        self._target_ring_pos = 0
        self._ring_offset = None
        self._ring_aligned = False
        self._yaw_angle = 0.0
        self.approach_threshold = 15.0  # mm

    def ring_offset_callback(self, msg):
        if not self._ring_detect_enabled:
            return
        if len(msg.data) >= 3:
            if math.isnan(msg.data[0]) or math.isnan(msg.data[2]):
                self._ring_offset = None
                self._ring_aligned = False
                return

            # 默认用质心
            ox, oy = msg.data[0], msg.data[1]

            # 三环模式 + 指定了目标环 -> 选对应环的偏移
            if len(msg.data) >= 10 and self._target_ring_pos in (1, 2, 3):
                idx = 4 + (self._target_ring_pos - 1) * 2
                if not math.isnan(msg.data[idx]):
                    ox, oy = msg.data[idx], msg.data[idx + 1]

            dist = math.sqrt(ox ** 2 + oy ** 2)
            self._ring_offset = {
                'offset_x': ox,
                'offset_y': oy,
                'distance': dist,
            }
            self._ring_aligned = dist < self.approach_threshold
        if len(msg.data) >= 4 and not math.isnan(msg.data[3]):
            self._yaw_angle = msg.data[3]


def test_three_ring_select():
    """三环模式, target_ring=1/2/3 分别选对应环"""
    tm = FakeTaskManager()

    # 质心=(10,10), ring1=(-5,3), ring2=(2,-1), ring3=(20,15), yaw=1.5
    msg = MockMsg([10.0, 10.0, 14.14, 1.5,
                   -5.0, 3.0, 2.0, -1.0, 20.0, 15.0])

    # target_ring=1 -> ring1=(-5, 3)
    tm._target_ring_pos = 1
    tm.ring_offset_callback(msg)
    assert tm._ring_offset['offset_x'] == -5.0
    assert tm._ring_offset['offset_y'] == 3.0
    expected_d = math.sqrt(25 + 9)
    assert abs(tm._ring_offset['distance'] - expected_d) < 0.01
    print(f"  ring1: offset=({tm._ring_offset['offset_x']}, "
          f"{tm._ring_offset['offset_y']}), d={tm._ring_offset['distance']:.2f} OK")

    # target_ring=2 -> ring2=(2, -1)
    tm._target_ring_pos = 2
    tm.ring_offset_callback(msg)
    assert tm._ring_offset['offset_x'] == 2.0
    assert tm._ring_offset['offset_y'] == -1.0
    print(f"  ring2: offset=({tm._ring_offset['offset_x']}, "
          f"{tm._ring_offset['offset_y']}), d={tm._ring_offset['distance']:.2f} OK")

    # target_ring=3 -> ring3=(20, 15)
    tm._target_ring_pos = 3
    tm.ring_offset_callback(msg)
    assert tm._ring_offset['offset_x'] == 20.0
    assert tm._ring_offset['offset_y'] == 15.0
    print(f"  ring3: offset=({tm._ring_offset['offset_x']}, "
          f"{tm._ring_offset['offset_y']}), d={tm._ring_offset['distance']:.2f} OK")


def test_fallback_centroid():
    """三环模式但 target_ring=0 -> 用质心"""
    tm = FakeTaskManager()
    tm._target_ring_pos = 0

    msg = MockMsg([10.0, 10.0, 14.14, 1.5,
                   -5.0, 3.0, 2.0, -1.0, 20.0, 15.0])
    tm.ring_offset_callback(msg)
    assert tm._ring_offset['offset_x'] == 10.0
    assert tm._ring_offset['offset_y'] == 10.0
    print(f"  target=0 回退质心: ({tm._ring_offset['offset_x']}, "
          f"{tm._ring_offset['offset_y']}) OK")


def test_single_ring_mode():
    """单环模式(4元素) -> 始终用质心, 不管target_ring"""
    tm = FakeTaskManager()
    tm._target_ring_pos = 2  # 即使指定了环号, 4元素消息没有per-ring数据

    msg = MockMsg([7.0, -3.0, 7.62, 0.5])
    tm.ring_offset_callback(msg)
    assert tm._ring_offset['offset_x'] == 7.0
    assert tm._ring_offset['offset_y'] == -3.0
    print(f"  单环模式: ({tm._ring_offset['offset_x']}, "
          f"{tm._ring_offset['offset_y']}) OK")


def test_nan_target_ring_fallback():
    """目标环数据为NaN -> 回退质心"""
    tm = FakeTaskManager()
    tm._target_ring_pos = 2

    # ring2的x是NaN
    msg = MockMsg([10.0, 10.0, 14.14, 1.5,
                   -5.0, 3.0, float('nan'), float('nan'), 20.0, 15.0])
    tm.ring_offset_callback(msg)
    assert tm._ring_offset['offset_x'] == 10.0, "应回退到质心"
    assert tm._ring_offset['offset_y'] == 10.0
    print(f"  ring2=NaN 回退质心: ({tm._ring_offset['offset_x']}, "
          f"{tm._ring_offset['offset_y']}) OK")


def test_all_nan():
    """全NaN -> _ring_offset=None"""
    tm = FakeTaskManager()
    tm._target_ring_pos = 1

    msg = MockMsg([float('nan')] * 10)
    tm.ring_offset_callback(msg)
    assert tm._ring_offset is None
    assert tm._ring_aligned is False
    print("  全NaN: offset=None OK")


def test_aligned_flag():
    """distance < threshold -> aligned=True"""
    tm = FakeTaskManager()
    tm._target_ring_pos = 1
    tm.approach_threshold = 15.0

    # ring1=(3, 4) -> d=5 < 15 -> aligned
    msg = MockMsg([10.0, 10.0, 14.14, 0.0,
                   3.0, 4.0, 2.0, -1.0, 20.0, 15.0])
    tm.ring_offset_callback(msg)
    assert tm._ring_aligned is True
    print(f"  d={tm._ring_offset['distance']:.1f} < 15: aligned=True OK")

    # ring3=(20, 15) -> d=25 > 15 -> not aligned
    tm._target_ring_pos = 3
    tm.ring_offset_callback(msg)
    assert tm._ring_aligned is False
    print(f"  d={tm._ring_offset['distance']:.1f} > 15: aligned=False OK")


def test_detect_disabled():
    """检测关闭时不更新"""
    tm = FakeTaskManager()
    tm._ring_detect_enabled = False
    tm._ring_offset = {'offset_x': 99, 'offset_y': 99, 'distance': 140}

    msg = MockMsg([1.0, 1.0, 1.41, 0.0])
    tm.ring_offset_callback(msg)
    assert tm._ring_offset['offset_x'] == 99, "检测关闭时不应更新"
    print("  检测关闭: 不更新 OK")


def test_yaw_update():
    """yaw角正常更新"""
    tm = FakeTaskManager()
    tm._target_ring_pos = 1

    msg = MockMsg([10.0, 10.0, 14.14, -2.5,
                   -5.0, 3.0, 2.0, -1.0, 20.0, 15.0])
    tm.ring_offset_callback(msg)
    assert tm._yaw_angle == -2.5
    print(f"  yaw={tm._yaw_angle} OK")


if __name__ == '__main__':
    tests = [
        ('三环选环', test_three_ring_select),
        ('回退质心', test_fallback_centroid),
        ('单环模式', test_single_ring_mode),
        ('NaN回退', test_nan_target_ring_fallback),
        ('全NaN', test_all_nan),
        ('aligned标志', test_aligned_flag),
        ('检测关闭', test_detect_disabled),
        ('yaw更新', test_yaw_update),
    ]

    passed = 0
    failed = 0
    for name, fn in tests:
        print(f'\n[{name}]')
        try:
            fn()
            passed += 1
        except AssertionError as e:
            print(f'  FAILED: {e}')
            failed += 1
        except Exception as e:
            print(f'  ERROR: {e}')
            failed += 1

    print(f'\n{"=" * 40}')
    print(f'结果: {passed} passed, {failed} failed')
