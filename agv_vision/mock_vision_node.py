#!/usr/bin/env python3
"""
仿真视觉/塔吊/世界状态模拟节点

一个节点替代真实环境中的 camera_node + qr_scan_node + ring_detect_node
以及STM32塔吊执行层, 为task_manager提供完整闭环反馈:

  1. /camera/image_raw  (30Hz) 按当前位姿合成相机画面:
     - 原料区: 转盘 + 6个彩色物块 (固定像素半径, 像素<->mm往返增益=1)
     - 粗加工区/暂存区: 三个同心圆环 + 环上物块
     - 二维码区: 白板二维码图案
     投影约定见 sim_world.py (u编码前进偏移, v编码左右偏移)。
  2. /qr_scan/result    触发后按距离门限返回任务码 (模拟扫码)
  3. /ring_detect/offset(20Hz) 使能时发布10元素mm偏移
     [cx,cy,dist,yaw, r1x,r1y,r2x,r2y,r3x,r3y], 与真实ring_detect_node一致
  4. /serial_bridge/crane_done  塔吊动作完成反馈 (带延时模拟执行)
     世界状态变更: 转盘取块 / 环上放置 / 环上取回 / 暂存码垛

塔吊放置/抓取按"就近环"物理规则执行 ( crane正前方45mm内的环 ),
与上位机逻辑解耦, 即使微调未完全收敛也能自洽运行。
"""

import math

import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String, Float64MultiArray

from agv_interfaces.msg import QRResult
from agv_vision.sim_world import (
    IMG_W, IMG_H, CX, CY, SX, SY, NOMINAL_STANDOFF_MM,
    ZONE_POSES, ZONE_NAMES,
    TURNTABLE_CENTER, TURNTABLE_RADIUS,
    PROCESS_RINGS, BUFFER_RINGS, RING_INNER_PX, RING_OUTER_PX,
    RING_CAPTURE_M, QR_BOARD,
    COLOR_BGR, COLOR_NAME, BG_GRAY, TT_DISC_GRAY, RING_GRAY,
    BLOCK_EDGE, BOARD_WHITE, QR_DARK,
    initial_tt_blocks, wrap_angle,
    body_to_world_offset, world_to_body_offset,
)


class MockVisionNode(Node):
    """合成视觉 + 塔吊 + 世界状态"""

    def __init__(self):
        super().__init__('mock_vision_node')

        # 参数
        self.declare_parameter('task_code', '452+321+254+312')
        self.declare_parameter('qr_detect_range', 0.38)   # 扫码有效距离 m
        self.declare_parameter('qr_delay', 0.3)           # 扫码处理延时 s
        self.declare_parameter('crane_delay', 1.0)        # 塔吊执行延时 s
        self.declare_parameter('zone_radius', 0.5)        # 区域判定半径 m
        self.declare_parameter('grab_gate_mm', 60.0)      # 转盘抓取就近门限

        self.task_code = self.get_parameter('task_code').value
        self.qr_detect_range = self.get_parameter('qr_detect_range').value
        self.qr_delay = self.get_parameter('qr_delay').value
        self.crane_delay = self.get_parameter('crane_delay').value
        self.zone_radius = self.get_parameter('zone_radius').value
        self.grab_gate_mm = self.get_parameter('grab_gate_mm').value

        # ---- 世界状态 ----
        self.tt_blocks = initial_tt_blocks()     # 转盘物块
        self.process_stacks = [[], [], []]       # 粗加工区环上物块 (栈)
        self.buffer_stacks = [[], [], []]       # 暂存区环上物块 (栈, 码垛)
        self.floor_blocks = []                   # 掉在地上的物块 (兜底)
        self.carried = []                        # 车上携带 (抓取顺序)
        self.last_select_ring = 0                # 最近SELECT_RING环位
        self.last_rawdata_world = None           # 最近RAWDATA世界点
        self._crane_busy_until = 0.0             # 塔吊去重

        # ---- 机器人位姿 (来自/sim/odom) ----
        self._pose = (0.75, 0.75, -math.pi / 2.0)
        self._has_odom = False

        # ---- 使能开关 ----
        self._ring_enabled = False
        self._qr_scheduled = []     # [(触发时刻, 函数)]
        self._pending = []          # [(执行时刻, 函数)]

        # ---- 订阅 ----
        self.sub_odom = self.create_subscription(
            Odometry, '/sim/odom', self.odom_callback, 10
        )
        self.sub_cmd = self.create_subscription(
            String, '/serial_bridge/cmd', self.cmd_callback, 10
        )
        self.sub_qr_trigger = self.create_subscription(
            Bool, '/qr_scan/trigger', self.qr_trigger_callback, 10
        )
        self.sub_ring_trigger = self.create_subscription(
            Bool, '/ring_detect/trigger', self.ring_trigger_callback, 10
        )

        # ---- 发布 ----
        self.pub_image = self.create_publisher(
            Image, '/camera/image_raw', 10
        )
        self.pub_qr = self.create_publisher(QRResult, '/qr_scan/result', 10)
        self.pub_ring_offset = self.create_publisher(
            Float64MultiArray, '/ring_detect/offset', 10
        )
        self.pub_crane_done = self.create_publisher(
            Bool, '/serial_bridge/crane_done', 10
        )

        # ---- 定时器 ----
        self.cam_timer = self.create_timer(1.0 / 30.0, self.camera_tick)
        self.ring_timer = self.create_timer(1.0 / 20.0, self.ring_tick)
        self.sched_timer = self.create_timer(0.02, self.schedule_tick)

        self.get_logger().info(
            f'仿真视觉节点启动 (任务码={self.task_code}, '
            f'扫码距离<={self.qr_detect_range}m, 塔吊延时={self.crane_delay}s)'
        )

    # ================================================================
    #                        位姿与投影
    # ================================================================

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self._pose = (p.x, p.y, math.atan2(siny, cosy))
        self._has_odom = True

    def _body_offset_mm(self, pt):
        """世界点 -> 车体系偏移(mm): (前进, 左)"""
        return world_to_body_offset(self._pose, pt)

    @staticmethod
    def _project(fwd_mm, left_mm):
        """车体偏移(mm) -> 像素 (合成相机投影, 见sim_world说明)"""
        u = CX + SX * (fwd_mm - NOMINAL_STANDOFF_MM)
        v = CY + SY * left_mm
        return int(round(u)), int(round(v))

    def _nearest_zone(self):
        """最近区域 (距离<=zone_radius), 否则None"""
        best, best_d = None, self.zone_radius
        for zid, (zx, zy, _) in ZONE_POSES.items():
            d = math.hypot(self._pose[0] - zx, self._pose[1] - zy)
            if d <= best_d:
                best, best_d = zid, d
        return best

    def _forward_point(self, dist_m):
        """车前方dist_m处的世界坐标"""
        x, y, yaw = self._pose
        return (x + dist_m * math.cos(yaw), y + dist_m * math.sin(yaw))

    # ================================================================
    #                        合成相机画面
    # ================================================================

    def camera_tick(self):
        frame = np.full((IMG_H, IMG_W, 3), BG_GRAY, dtype=np.uint8)

        zone = self._nearest_zone()
        if zone == 2:
            self._draw_material_scene(frame)
        elif zone == 3:
            self._draw_ring_scene(frame, PROCESS_RINGS, self.process_stacks)
        elif zone == 4:
            self._draw_ring_scene(frame, BUFFER_RINGS, self.buffer_stacks)
        elif zone == 1:
            self._draw_qr_scene(frame)

        self._publish_image(frame)

    def _draw_material_scene(self, frame):
        """原料区: 转盘 + 物块"""
        # 转盘盘面
        ef, el = self._body_offset_mm(TURNTABLE_CENTER)
        u, v = self._project(ef, el)
        r_disc = int(TURNTABLE_RADIUS * 1000.0 * SX)
        cv2.circle(frame, (u, v), r_disc, TT_DISC_GRAY, -1)

        # 物块
        for blk in self.tt_blocks:
            ef, el = self._body_offset_mm(blk['pos'])
            u, v = self._project(ef, el)
            r = blk['radius_px']
            if self._in_frame(u, v, r):
                cv2.circle(frame, (u, v), r, COLOR_BGR[blk['color']], -1)
                cv2.circle(frame, (u, v), r, BLOCK_EDGE, 2)

    def _draw_ring_scene(self, frame, rings, stacks):
        """粗加工区/暂存区: 环组 + 环上物块"""
        for i, rpos in enumerate(rings):
            ef, el = self._body_offset_mm(rpos)
            u, v = self._project(ef, el)
            if not self._in_frame(u, v, RING_OUTER_PX + 4):
                continue
            # 环带: 外圈灰 + 内圈填回地面色
            cv2.circle(frame, (u, v), RING_OUTER_PX, RING_GRAY, -1)
            cv2.circle(frame, (u, v), RING_INNER_PX, BG_GRAY, -1)

            # 环上物块 (栈顶可见)
            stack = stacks[i]
            if stack:
                top_color = stack[-1]
                cv2.circle(frame, (u, v), RING_INNER_PX - 2,
                           COLOR_BGR[top_color], -1)
                edge = (255, 255, 255) if len(stack) >= 2 else BLOCK_EDGE
                cv2.circle(frame, (u, v), RING_INNER_PX - 2, edge, 2)

            # 环编号
            cv2.putText(frame, str(i + 1), (u - 5, v - RING_OUTER_PX - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

        # 地面散落物块
        for blk in self.floor_blocks:
            ef, el = self._body_offset_mm(blk['pos'])
            u, v = self._project(ef, el)
            if self._in_frame(u, v, 24):
                cv2.circle(frame, (u, v), 24, COLOR_BGR[blk['color']], -1)
                cv2.circle(frame, (u, v), 24, BLOCK_EDGE, 2)

    def _draw_qr_scene(self, frame):
        """二维码区: 白板 + 装饰性二维码图案"""
        ef, el = self._body_offset_mm(QR_BOARD)
        u, v = self._project(ef, el)
        half = 110
        x1, y1 = u - half, v - half
        x2, y2 = u + half, v + half
        cv2.rectangle(frame, (x1, y1), (x2, y2), BOARD_WHITE, -1)
        cv2.rectangle(frame, (x1, y1), (x2, y2), QR_DARK, 3)

        # 三个定位角 (装饰, 模拟QR finder pattern)
        for (fx, fy) in ((x1 + 25, y1 + 25), (x2 - 25, y1 + 25),
                         (x1 + 25, y2 - 25)):
            cv2.rectangle(frame, (fx - 18, fy - 18), (fx + 18, fy + 18),
                          QR_DARK, -1)
            cv2.rectangle(frame, (fx - 8, fy - 8), (fx + 8, fy + 8),
                          BOARD_WHITE, -1)
        # 中心伪随机点阵 (确定性)
        rng = np.random.RandomState(42)
        for i in range(9):
            for j in range(9):
                if rng.rand() > 0.5:
                    px = x1 + 60 + i * 12
                    py = y1 + 60 + j * 12
                    cv2.rectangle(frame, (px, py), (px + 9, py + 9),
                                  QR_DARK, -1)

    @staticmethod
    def _in_frame(u, v, r):
        return (-r < u < IMG_W + r) and (-r < v < IMG_H + r)

    def _publish_image(self, frame):
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_main'
        msg.height = IMG_H
        msg.width = IMG_W
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = IMG_W * 3
        msg.data = frame.tobytes()
        self.pub_image.publish(msg)

    # ================================================================
    #                        二维码模拟
    # ================================================================

    def qr_trigger_callback(self, msg):
        if not msg.data:
            return
        t_fire = self.get_clock().now().nanoseconds / 1e9 + self.qr_delay
        self._qr_scheduled.append((t_fire, self._do_qr_scan))
        self.get_logger().info('收到扫码触发')

    def _do_qr_scan(self):
        """按距离门限返回扫码结果"""
        result = QRResult()
        result.header.stamp = self.get_clock().now().to_msg()

        x, y, yaw = self._pose
        # 二维码板在+x墙上: 正向距离 + 横向对准
        dist = QR_BOARD[0] - x
        lateral = abs(y - QR_BOARD[1])
        facing = abs(wrap_angle(yaw)) < math.radians(30.0)

        if 0.0 < dist <= self.qr_detect_range and lateral < 0.3 and facing:
            result.detected = True
            result.data = self.task_code
            result.parse_ok = True
            result.confidence = 0.99
            self._fill_qr_fields(result)
            self.get_logger().info(
                f'扫码成功 (d={dist*1000:.0f}mm): {self.task_code}'
            )
        else:
            result.detected = False
            result.data = ''
            result.parse_ok = False
            result.confidence = 0.0
            self.get_logger().info(
                f'扫码失败 (d={dist*1000:.0f}mm, '
                f'需<={self.qr_detect_range*1000:.0f}mm)'
            )
        self.pub_qr.publish(result)

    def _fill_qr_fields(self, result):
        """解析任务码填充消息字段 (与QRDetector.parse_qr_data一致)"""
        parts = self.task_code.split('+')
        if len(parts) != 4:
            return
        try:
            result.batch1_colors = [int(c) for c in parts[0][:3]]
            result.batch1_positions = [int(c) for c in parts[1][:3]]
            result.batch2_colors = [int(c) for c in parts[2][:3]]
            result.batch2_positions = [int(c) for c in parts[3][:3]]
        except ValueError:
            result.parse_ok = False

    # ================================================================
    #                        圆环偏移模拟
    # ================================================================

    def ring_trigger_callback(self, msg):
        self._ring_enabled = msg.data
        self.get_logger().info(
            f'圆环检测 {"开启" if msg.data else "停止"}'
        )

    def ring_tick(self):
        """20Hz发布圆环mm偏移 (10元素, 与ring_detect_node格式一致)"""
        if not self._ring_enabled or not self._has_odom:
            return

        zone = self._nearest_zone()
        if zone == 3:
            rings = PROCESS_RINGS
        elif zone == 4:
            rings = BUFFER_RINGS
        else:
            rings = None

        data = [float('nan')] * 10
        visible = []
        if rings is not None:
            for i, rpos in enumerate(rings):
                ef, el = self._body_offset_mm(rpos)
                u, v = self._project(ef, el)
                if 8 <= u <= IMG_W - 8 and 8 <= v <= IMG_H - 8:
                    ox = ef - NOMINAL_STANDOFF_MM
                    oy = el
                    data[4 + i * 2] = ox
                    data[4 + i * 2 + 1] = oy
                    visible.append((ox, oy))

        if visible:
            cx_mm = sum(o[0] for o in visible) / len(visible)
            cy_mm = sum(o[1] for o in visible) / len(visible)
            data[0] = cx_mm
            data[1] = cy_mm
            data[2] = math.hypot(cx_mm, cy_mm)
            data[3] = 0.0    # yaw: 场地环组与车位平行, 无偏航

        msg = Float64MultiArray()
        msg.data = data
        self.pub_ring_offset.publish(msg)

    # ================================================================
    #                        串口指令 (塔吊/转盘/RAWDATA)
    # ================================================================

    def cmd_callback(self, msg):
        parts = msg.data.strip().split()
        if not parts:
            return
        cmd = parts[0].upper()

        try:
            if cmd == 'SELECT_RING' and len(parts) >= 2:
                self.last_select_ring = int(parts[1])

            elif cmd == 'RAWDATA' and len(parts) >= 3:
                x_mm, y_mm = float(parts[1]), float(parts[2])
                dx, dy = body_to_world_offset(self._pose, x_mm, y_mm)
                self.last_rawdata_world = (
                    self._pose[0] + dx, self._pose[1] + dy
                )

            elif cmd == 'CRANE_EXECUTE' and len(parts) >= 2:
                action = int(parts[1])
                now = self.get_clock().now().nanoseconds / 1e9
                # 连发10帧去重: 0.5s内只执行一次
                if now < self._crane_busy_until:
                    return
                self._crane_busy_until = now + 0.5
                self._pending.append(
                    (now + self.crane_delay, lambda: self._crane_effect(action))
                )
                self.get_logger().info(
                    f'塔吊执行: {"放置" if action == 0 else "抓取"} '
                    f'({self.crane_delay}s后完成)'
                )
        except (ValueError, IndexError):
            pass

    # ================================================================
    #                        塔吊物理效果
    # ================================================================

    def _crane_effect(self, action):
        """延时后的塔吊实际效果 (按物理就近规则)"""
        zone = self._nearest_zone()

        if zone == 2:
            if action == 1:
                self._grab_from_turntable()
        elif zone == 3:
            self._ring_op(PROCESS_RINGS, self.process_stacks, action)
        elif zone == 4:
            self._ring_op(BUFFER_RINGS, self.buffer_stacks, action)
        else:
            self.get_logger().warn('塔吊动作时无有效区域, 忽略')

        # 完成反馈
        msg = Bool()
        msg.data = True
        self.pub_crane_done.publish(msg)

    def _grab_from_turntable(self):
        """转盘抓取: 取RAWDATA世界点最近的物块"""
        if not self.tt_blocks:
            self.get_logger().warn('转盘已空, 抓取失败')
            return

        target = self.last_rawdata_world or self._forward_point(0.30)
        best, best_d = None, float('inf')
        for blk in self.tt_blocks:
            d = math.hypot(blk['pos'][0] - target[0],
                           blk['pos'][1] - target[1])
            if d < best_d:
                best, best_d = blk, d

        gate = self.grab_gate_mm / 1000.0
        if best_d > gate * 2.0:
            self.get_logger().warn(
                f'RAWDATA点附近无物块 (最近{best_d*1000:.0f}mm), 抓取失败'
            )
            return

        self.tt_blocks.remove(best)
        self.carried.append(best['color'])
        self.get_logger().info(
            f'转盘抓取: {COLOR_NAME[best["color"]]}({best["color"]}) '
            f'(距RAWDATA点{best_d*1000:.0f}mm), '
            f'车上现有{self.carried}'
        )

    def _ring_op(self, rings, stacks, action):
        """环上放置/抓取: crane正前方就近环"""
        fp = self._forward_point(NOMINAL_STANDOFF_MM / 1000.0)
        best_i, best_d = -1, float('inf')
        for i, rpos in enumerate(rings):
            d = math.hypot(rpos[0] - fp[0], rpos[1] - fp[1])
            if d < best_d:
                best_i, best_d = i, d

        near_ring = best_i if best_d <= RING_CAPTURE_M else -1

        if action == 0:
            # 放置: 车上取首个 (抓取顺序 = 放置顺序, 上位机意图一致)
            if not self.carried:
                self.get_logger().warn('放置时车上无物块')
                return
            color = self.carried.pop(0)
            if near_ring >= 0:
                stacks[near_ring].append(color)
                self.get_logger().info(
                    f'放置到环{near_ring + 1}: '
                    f'{COLOR_NAME[color]}({color}), '
                    f'栈深={len(stacks[near_ring])}'
                )
            else:
                self.floor_blocks.append({'color': color, 'pos': fp})
                self.get_logger().warn(
                    f'就近无环({best_d*1000:.0f}mm), 物块落地'
                )
        else:
            # 抓取: 就近环栈顶, 否则就近地面物块
            if near_ring >= 0 and stacks[near_ring]:
                color = stacks[near_ring].pop()
                self.carried.append(color)
                self.get_logger().info(
                    f'从环{near_ring + 1}取回: {COLOR_NAME[color]}({color})'
                )
                return
            fb, fbd = None, float('inf')
            for blk in self.floor_blocks:
                d = math.hypot(blk['pos'][0] - fp[0],
                               blk['pos'][1] - fp[1])
                if d < fbd:
                    fb, fbd = blk, d
            if fb is not None and fbd <= 0.06:
                self.floor_blocks.remove(fb)
                self.carried.append(fb['color'])
                self.get_logger().info(
                    f'从地面取回: {COLOR_NAME[fb["color"]]}'
                )
            else:
                self.get_logger().warn('取回失败: 就近无可抓物块')

    # ================================================================
    #                        调度
    # ================================================================

    def schedule_tick(self):
        """处理延时任务 (扫码/塔吊)"""
        now = self.get_clock().now().nanoseconds / 1e9

        if self._qr_scheduled:
            due = [t for t in self._qr_scheduled if t[0] <= now]
            for t in due:
                self._qr_scheduled.remove(t)
            for _, fn in due:
                fn()

        if self._pending:
            due = [t for t in self._pending if t[0] <= now]
            for t in due:
                self._pending.remove(t)
            for _, fn in due:
                fn()


def main(args=None):
    rclpy.init(args=args)
    node = MockVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
