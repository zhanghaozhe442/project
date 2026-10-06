#!/usr/bin/env python3
"""
仿真底盘车体积分 + pygame场地俯视图

职责:
  1. 订阅 /cmd_vel, 对全向底盘位姿做数值积分, 发布 /sim/odom (Odometry)
  2. pygame窗口实时绘制场地俯视图 (区域/障碍/转盘/环组/机器人)

odom -> cmd_vel -> odom 闭环, sim_motion_controller 消费odom。
将来升级Gazebo时, 用差速/全向控制器插件替换本节点即可,
cmd_vel/odom 接口保持不变。

无显示环境(或pygame未安装)时自动降级为纯积分模式, 不弹窗。
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Quaternion
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from agv_vision.sim_world import (
    FIELD_SIZE, ZONE_POSES, ZONE_NAMES, OBSTACLES,
    TURNTABLE_CENTER, TURNTABLE_RADIUS,
    PROCESS_RINGS, BUFFER_RINGS, QR_BOARD, wrap_angle,
)

# pygame 可选依赖: 失败则降级为无显示模式
try:
    import pygame
    PYGAME_OK = True
except Exception:
    pygame = None
    PYGAME_OK = False


class SimChassis2D(Node):
    """全向底盘积分 + 场地俯视图"""

    SCALE = 300            # 像素/米
    MARGIN = 30            # 窗口边距
    HUD_H = 60             # 底部HUD高度
    RATE_HZ = 30.0         # 积分/发布频率

    def __init__(self):
        super().__init__('sim_chassis_2d')

        # 初始位姿 = 启停区
        self.declare_parameter('x0', ZONE_POSES[0][0])
        self.declare_parameter('y0', ZONE_POSES[0][1])
        self.declare_parameter('yaw0_deg', math.degrees(ZONE_POSES[0][2]))
        self.declare_parameter('enable_window', True)

        self._x = self.get_parameter('x0').value
        self._y = self.get_parameter('y0').value
        self._yaw = math.radians(self.get_parameter('yaw0_deg').value)

        self._last_cmd = Twist()
        self._last_cmd_time = self.get_clock().now().nanoseconds / 1e9
        self._last_status = ''

        # pygame 窗口
        self._screen = None
        self.running = True
        self._want_window = (
            self.get_parameter('enable_window').value and PYGAME_OK
        )
        if self._want_window:
            self._init_pygame()
        else:
            if not PYGAME_OK:
                self.get_logger().warn(
                    'pygame不可用, 降级为无显示纯积分模式'
                )

        # 订阅
        self.sub_cmd = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10
        )
        self.sub_status = self.create_subscription(
            String, '/task/status', self.status_callback, 10
        )

        # 发布 odom
        self.pub_odom = self.create_publisher(Odometry, '/sim/odom', 10)

        # 积分定时器
        self.timer = self.create_timer(1.0 / self.RATE_HZ, self.integrate_tick)

        self.get_logger().info(
            f'仿真底盘启动 (起点=({self._x:.2f},{self._y:.2f}), '
            f'窗口={"开" if self._screen else "关"})'
        )

    # ================================================================
    #                        pygame 初始化
    # ================================================================

    def _init_pygame(self):
        try:
            pygame.init()
            size = self._field_px() + self.MARGIN * 2
            self._win_w = size
            self._win_h = size + self.HUD_H
            self._screen = pygame.display.set_mode((self._win_w, self._win_h))
            pygame.display.set_caption('AGV Sim - Field Top View')
            self._font = pygame.font.SysFont(None, 18)
            # 命名避开 rclpy Node 内部的 self._clock (ROS时钟句柄)
            self._pg_clock = pygame.time.Clock()
        except Exception as e:
            self.get_logger().warn(f'pygame初始化失败, 降级无显示: {e}')
            self._screen = None

    def _field_px(self):
        return int(FIELD_SIZE * self.SCALE)

    def _w2s(self, wx, wy):
        """世界坐标 -> 屏幕像素 (y翻转)"""
        half = FIELD_SIZE / 2.0
        sx = self.MARGIN + int((wx + half) * self.SCALE)
        sy = self.MARGIN + int((half - wy) * self.SCALE)
        return sx, sy

    # ================================================================
    #                        回调
    # ================================================================

    def cmd_vel_callback(self, msg):
        self._last_cmd = msg
        self._last_cmd_time = self.get_clock().now().nanoseconds / 1e9

    def status_callback(self, msg):
        self._last_status = msg.data

    # ================================================================
    #                        积分
    # ================================================================

    def integrate_tick(self):
        """数值积分位姿并发布odom"""
        now = self.get_clock().now().nanoseconds / 1e9

        # 指令超时保护: 0.5s无新cmd_vel -> 视为0速
        cmd = self._last_cmd
        if now - self._last_cmd_time > 0.5:
            cmd = Twist()

        dt = 1.0 / self.RATE_HZ
        c, s = math.cos(self._yaw), math.sin(self._yaw)
        vx, vy, wz = cmd.linear.x, cmd.linear.y, cmd.angular.z

        # 全向底盘: 车体速度 -> 世界速度
        self._x += (vx * c - vy * s) * dt
        self._y += (vx * s + vy * c) * dt
        self._yaw = wrap_angle(self._yaw + wz * dt)

        # 场地边界软限位
        half = FIELD_SIZE / 2.0 - 0.12
        self._x = max(-half, min(half, self._x))
        self._y = max(-half, min(half, self._y))

        self._publish_odom(now)

        # 绘图 + 事件
        if self._screen is not None:
            self._handle_events()
            self._draw()

    def _publish_odom(self, now_sec):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x = self._x
        msg.pose.pose.position.y = self._y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation = self._yaw_to_quat(self._yaw)
        self.pub_odom.publish(msg)

    @staticmethod
    def _yaw_to_quat(yaw):
        q = Quaternion()
        q.z = math.sin(yaw / 2.0)
        q.w = math.cos(yaw / 2.0)
        return q

    # ================================================================
    #                        绘制
    # ================================================================

    def _handle_events(self):
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                self.running = False
            elif ev.type == pygame.KEYDOWN and ev.key in (
                pygame.K_q, pygame.K_ESCAPE
            ):
                self.running = False

    def _draw(self):
        scr = self._screen
        scr.fill((35, 40, 45))

        # 场地底色
        fpx = self._field_px()
        pygame.draw.rect(
            scr, (190, 190, 185),
            (self.MARGIN, self.MARGIN, fpx, fpx)
        )

        # 障碍物
        for (ox, oy, ow, oh) in OBSTACLES:
            cx, cy = self._w2s(ox, oy)
            w = int(ow * self.SCALE)
            h = int(oh * self.SCALE)
            pygame.draw.rect(
                scr, (150, 100, 95),
                (cx - w // 2, cy - h // 2, w, h)
            )

        # 转盘
        tx, ty = self._w2s(*TURNTABLE_CENTER)
        pygame.draw.circle(
            scr, (150, 150, 155), (tx, ty),
            int(TURNTABLE_RADIUS * self.SCALE)
        )

        # 粗加工区环组 (蓝紫色)
        for i, (rx, ry) in enumerate(PROCESS_RINGS):
            px, py = self._w2s(rx, ry)
            pygame.draw.circle(scr, (80, 80, 160), (px, py), 14, 3)
            self._label(scr, str(i + 1), px, py, (80, 80, 160))

        # 暂存区环组 (绿色)
        for i, (rx, ry) in enumerate(BUFFER_RINGS):
            px, py = self._w2s(rx, ry)
            pygame.draw.circle(scr, (80, 140, 90), (px, py), 14, 3)
            self._label(scr, str(i + 1), px, py, (80, 140, 90))

        # 二维码板 (白板)
        bx, by = self._w2s(QR_BOARD[0], QR_BOARD[1])
        pygame.draw.rect(scr, (240, 240, 240), (bx - 4, by - 45, 8, 90))

        # 区域标记
        for zid, (zx, zy, zyaw) in ZONE_POSES.items():
            px, py = self._w2s(zx, zy)
            pygame.draw.circle(scr, (255, 160, 40), (px, py), 6, 2)
            self._label(scr, f'{zid}:{ZONE_NAMES[zid]}', px, py - 14,
                        (120, 90, 40))

        # 机器人 (多边形 + 航向线)
        self._draw_robot(scr)

        # HUD
        self._draw_hud(scr)

        pygame.display.flip()
        self._pg_clock.tick(self.RATE_HZ)

    def _draw_robot(self, scr):
        cx, cy = self._w2s(self._x, self._y)
        L, W = 0.22, 0.18      # 机器人长宽 (m)
        hl, hw = L / 2.0, W / 2.0
        c, s = math.cos(self._yaw), math.sin(self._yaw)

        # 车体四角 (世界系)
        corners_local = [
            (hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)
        ]
        pts = []
        for lx, ly in corners_local:
            wx = self._x + lx * c - ly * s
            wy = self._y + lx * s + ly * c
            pts.append(self._w2s(wx, wy))
        pygame.draw.polygon(scr, (70, 130, 255), pts)
        pygame.draw.polygon(scr, (30, 60, 140), pts, 2)

        # 航向线
        hx = self._x + hl * c
        hy = self._y + hl * s
        pygame.draw.line(scr, (255, 60, 60), (cx, cy), self._w2s(hx, hy), 3)

    def _draw_hud(self, scr):
        top = self.MARGIN * 2 + self._field_px() + 6
        lines = [
            f'pose: x={self._x:.3f} y={self._y:.3f} '
            f'yaw={math.degrees(self._yaw):.1f}deg',
            f'cmd_vel: vx={self._last_cmd.linear.x:.2f} '
            f'vy={self._last_cmd.linear.y:.2f} '
            f'wz={self._last_cmd.angular.z:.2f}',
            f'task: {self._last_status[:70]}',
        ]
        for i, line in enumerate(lines):
            img = self._font.render(line, True, (230, 230, 230))
            scr.blit(img, (10, top + i * 18))

    def _label(self, scr, text, x, y, color):
        img = self._font.render(text, True, color)
        rect = img.get_rect(center=(x, y))
        scr.blit(img, rect)

    def close(self):
        if self._screen is not None:
            try:
                pygame.quit()
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = SimChassis2D()
    try:
        # 自定义主循环: 需要持续处理pygame事件
        while rclpy.ok() and node.running:
            rclpy.spin_once(node, timeout_sec=0.02)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
