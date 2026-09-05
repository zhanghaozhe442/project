#!/usr/bin/env python3
"""
仿真世界共享常量 - 场地几何 / 区域位姿 / 颜色 / 合成相机参数

供 sim_motion_controller / sim_chassis_2d / mock_vision_node 共用。
单位: 米(m)、弧度(rad)。相机内参与 task_manager 默认参数一致。

坐标约定 (与 task_manager 的 MOVE_REL/CIRCLE_CENTRE 语义一致):
  - 车体系: x = 前进方向(+), y = 左(+), 单位mm
  - 世界系: ROS标准, x右 y上, 逆时针yaw为正

合成相机投影约定 (闭环收敛的核心设计):
  像素 u(水平) 编码 前进方向偏移, v(垂直) 编码 左右偏移,
  均以"标称站立距离"NOMINAL_STANDOFF为零点:
      u = CX + SX * (e_fwd_mm - NOMINAL_STANDOFF_MM)
      v = CY + SY * e_left_mm
  物块按固定像素半径绘制 -> coord_converter 用尺寸反推的深度恒为Z0,
  像素->mm往返增益严格为1, MOVE_REL/CIRCLE_CENTRE闭环精确收敛。
"""

import math

# ================================================================
# 场地几何 (米)
# ================================================================

FIELD_SIZE = 2.4                # 2400mm x 2400mm 正方形场地

# 区域位姿 (x, y, yaw) - MOVE_ABS 导航目标位姿
ZONE_POSES = {
    0: (0.75, 0.75, math.radians(-90.0)),    # 启停区
    1: (0.80, 0.00, math.radians(0.0)),      # 二维码板前 (面向+x墙板)
    2: (0.00, 0.45, math.radians(90.0)),     # 原料区 (面向转盘)
    3: (0.02, -0.53, math.radians(-90.0)),   # 粗加工区 (面向环组, 故意留2cm偏移跑居中)
    4: (-0.53, 0.035, math.radians(180.0)),  # 暂存区 (面向环组)
}

ZONE_NAMES = {
    0: 'START',
    1: 'QR',
    2: 'MATERIAL',
    3: 'PROCESS',
    4: 'BUFFER',
}

# 中央障碍物 (x, y, w, h) - 仅视觉装饰, 仿真不做碰撞检测
OBSTACLES = [
    (0.45, 0.45, 0.45, 0.40),
    (-0.45, 0.45, 0.45, 0.40),
    (0.45, -0.45, 0.45, 0.40),
    (-0.45, -0.45, 0.45, 0.40),
]

# 转盘 (原料区, 场地内置供料转盘)
TURNTABLE_CENTER = (0.0, 0.95)
TURNTABLE_RADIUS = 0.22

# 机器人与目标平面的标称站立距离 (m / mm)
STANDOFF_MATERIAL = 0.30
PROCESS_STANDOFF = 0.30
BUFFER_STANDOFF = 0.30
NOMINAL_STANDOFF_MM = 300.0     # 合成相机投影零点 (三个场景都是300mm)

# 转盘物块布局 (世界坐标): 6个槽位一字排开, 面向机器人
TT_BLOCK_PITCH = 0.065          # 槽位间距65mm
TT_BLOCK_ROW_Y = 0.75           # 物块排世界y (车在y=0.45, 正前方300mm)

INITIAL_TT_COLORS = [4, 5, 2, 2, 5, 4]        # 转盘6物块颜色 (默认任务码452/254)
INITIAL_TT_RADIUS = [18, 19, 24, 21, 18, 19]  # 绘制像素半径 (不等大, 保证
#   detect_all"面积最大"确定性选中靠近中间的槽位, 避免居中后两端物块出画)

# 粗加工区环组 (世界坐标, 环心), 间距80mm
PROCESS_RINGS = [
    (-0.08, -0.83),   # 位置1
    (0.00, -0.83),    # 位置2
    (0.08, -0.83),    # 位置3
]

# 暂存区环组, 间距80mm
BUFFER_RINGS = [
    (-0.83, 0.115),   # 位置1
    (-0.83, 0.035),   # 位置2
    (-0.83, -0.045),  # 位置3
]

RING_INNER_PX = 24    # 环内圈像素半径 (对应50mm内径)
RING_OUTER_PX = 34    # 环外圈像素半径 (对应~71mm外径, 环间距80mm不重叠)
RING_CAPTURE_M = 0.045  # 塔吊放置/抓取时"就近环"判定半径

# 二维码板 (+x墙上)
QR_BOARD = (1.20, 0.0)

# ================================================================
# 合成相机参数 (与task_manager默认内参一致)
# ================================================================

IMG_W, IMG_H = 640, 480
CX, CY = 320, 240
FX, FY = 746.69, 748.16
F_AVG = (FX + FY) / 2.0

# 物块基准像素半径 (最大物块) -> 标称深度Z0
BLOCK_PX_RADIUS = 24
Z0 = F_AVG * 50.0 / (2.0 * BLOCK_PX_RADIUS)   # ≈778.6mm
SX = FX / Z0    # 水平比例: 像素/mm (前进方向偏移)
SY = FY / Z0    # 垂直比例: 像素/mm (左右偏移)

# ================================================================
# 颜色 (BGR) - 经MaterialDetector HSV阈值逐一验证可检出
# ================================================================

COLOR_BGR = {
    1: (0, 0, 230),       # 红
    2: (0, 200, 255),     # 黄
    3: (255, 80, 0),      # 蓝
    4: (0, 210, 0),       # 绿
    5: (15, 15, 15),      # 黑 (V=15 <= 55, 命中黑色阈值)
    6: (255, 210, 130),   # 浅蓝
}

COLOR_NAME = {
    1: 'RED', 2: 'YELLOW', 3: 'BLUE',
    4: 'GREEN', 5: 'BLACK', 6: 'LBLUE',
}

BG_GRAY = (110, 110, 110)        # 相机画面背景 (地面灰, V=110不触发黑色)
TT_DISC_GRAY = (85, 85, 85)      # 转盘盘面 (V=85>55, 不会被误检为黑)
RING_GRAY = (70, 70, 70)         # 圆环环带 (V=70>55)
BLOCK_EDGE = (60, 60, 60)        # 物块描边 (必须>55, 防黑色误检)
BOARD_WHITE = (240, 240, 240)    # 二维码板白板
QR_DARK = (20, 20, 20)           # 二维码图案


def initial_tt_blocks():
    """生成转盘初始物块列表 (世界坐标)"""
    blocks = []
    for i, (color, radius) in enumerate(zip(INITIAL_TT_COLORS, INITIAL_TT_RADIUS)):
        x_tt = (i - 2.5) * TT_BLOCK_PITCH
        blocks.append({
            'color': color,
            'pos': (TURNTABLE_CENTER[0] + x_tt, TT_BLOCK_ROW_Y),
            'radius_px': radius,
        })
    return blocks


def wrap_angle(a):
    """角度归一化到 [-pi, pi]"""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def body_to_world_offset(pose, fwd_mm, left_mm):
    """车体偏移(mm) -> 世界偏移(m)

    :param pose: (x, y, yaw) 当前世界位姿
    :param fwd_mm: 前进方向偏移 mm
    :param left_mm: 左方向偏移 mm
    :return: (dx_m, dy_m) 世界系偏移
    """
    _, _, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    f, l = fwd_mm / 1000.0, left_mm / 1000.0
    return f * c - l * s, f * s + l * c


def world_to_body_offset(pose, target):
    """世界两点连线 -> 车体系偏移(mm)

    :param pose: (x, y, yaw) 当前世界位姿
    :param target: (tx, ty) 目标世界坐标
    :return: (fwd_mm, left_mm)
    """
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = target[0] - x, target[1] - y
    fwd = dx * c + dy * s
    left = -dx * s + dy * c
    return fwd * 1000.0, left * 1000.0
