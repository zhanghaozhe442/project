#!/usr/bin/env python3
"""
仿真底盘运动控制器 - 替代STM32底盘的运动执行层

订阅 /serial_bridge/cmd (String), 把文本指令转成 /cmd_vel (Twist),
并模拟STM32的到位反馈:
  - /serial_bridge/car_reached    (Bool) 移动到位
  - /serial_bridge/rotate_reached (Bool) 旋转到位

只模拟底盘移动, 不管塔吊/转盘 (塔吊由mock_vision_node负责)。
位姿来自 /sim/odom (sim_chassis_2d积分发布), 将来换Gazebo时
本节点接口不变 (cmd_vel/odom是差速插件标准接口)。

支持的指令 (与serial_bridge_node解析格式一致):
  MOVE_ABS zone_id          绝对导航: 转向->直行->转向目标航向
  MOVE_REL x y t            相对移动(mm): x前进(+) y左(+), 全向直行
  CIRCLE_CENTRE ox oy       圆心微调(mm): 语义同MOVE_REL, <0.5mm视为已对准
  ROTATE angle speed        原地旋转(度), 完成后发rotate_reached
  其他(SELECT_RING/RAWDATA/CRANE_EXECUTE/QRCODE/LED等) -> 忽略

连发10帧防丢包 -> 相同指令0.4s窗口内去重。
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Bool

from agv_vision.sim_world import ZONE_POSES, wrap_angle


class SimMotionController(Node):
    """底盘运动仿真控制器"""

    # 运动阶段
    PH_IDLE = 'idle'
    PH_NAV_TURN1 = 'nav_turn1'     # 导航: 转向目标方位
    PH_NAV_DRIVE = 'nav_drive'     # 导航: 直行
    PH_NAV_TURN2 = 'nav_turn2'     # 导航: 转向目标航向
    PH_REL_DRIVE = 'rel_drive'     # 相对移动 (全向)
    PH_ROTATE = 'rotate'           # 原地旋转

    def __init__(self):
        super().__init__('sim_motion_controller')

        # 参数
        self.declare_parameter('v_max', 0.5)          # 最大线速度 m/s
        self.declare_parameter('w_max', 1.8)          # 最大角速度 rad/s
        self.declare_parameter('k_v', 2.5)            # 直行速度比例
        self.declare_parameter('k_w', 5.0)            # 转向角速度比例
        self.declare_parameter('k_rel', 4.0)          # 相对移动速度比例
        self.declare_parameter('pos_tol', 0.008)      # 位置到位阈值 m
        self.declare_parameter('yaw_tol_deg', 1.5)    # 航向到位阈值 度
        self.declare_parameter('dedupe_window', 0.4)  # 重复指令去重窗口 s
        self.declare_parameter('control_rate', 30.0)  # 控制频率 Hz

        self.v_max = self.get_parameter('v_max').value
        self.w_max = self.get_parameter('w_max').value
        self.k_v = self.get_parameter('k_v').value
        self.k_w = self.get_parameter('k_w').value
        self.k_rel = self.get_parameter('k_rel').value
        self.pos_tol = self.get_parameter('pos_tol').value
        self.yaw_tol = math.radians(self.get_parameter('yaw_tol_deg').value)
        self.dedupe_window = self.get_parameter('dedupe_window').value

        # 当前位姿 (来自 /sim/odom)
        self._x = 0.75
        self._y = 0.75
        self._yaw = -math.pi / 2.0
        self._has_odom = False

        # 运动状态
        self._phase = self.PH_IDLE
        self._goal = (0.0, 0.0)          # 直行目标点 (世界)
        self._goal_yaw = 0.0             # 目标航向
        self._rel_goal = (0.0, 0.0)      # 相对移动目标点 (世界)

        # 指令去重 (连发10帧防丢包 -> 窗口内相同指令只处理一次)
        self._last_cmd = {}

        # 订阅
        self.sub_cmd = self.create_subscription(
            String, '/serial_bridge/cmd', self.cmd_callback, 10
        )
        self.sub_odom = self.create_subscription(
            Odometry, '/sim/odom', self.odom_callback, 10
        )

        # 发布
        self.pub_cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_car_reached = self.create_publisher(
            Bool, '/serial_bridge/car_reached', 10
        )
        self.pub_rotate_reached = self.create_publisher(
            Bool, '/serial_bridge/rotate_reached', 10
        )

        # 控制定时器
        rate = self.get_parameter('control_rate').value
        self.timer = self.create_timer(1.0 / rate, self.control_tick)

        self.get_logger().info(
            f'仿真底盘控制器启动 (v_max={self.v_max}, w_max={self.w_max}, '
            f'pos_tol={self.pos_tol*1000:.0f}mm)'
        )

    # ================================================================
    #                           回调
    # ================================================================

    def odom_callback(self, msg):
        """更新当前位姿"""
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        # 四元数 -> yaw
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self._x, self._y = p.x, p.y
        self._yaw = math.atan2(siny_cosp, cosy_cosp)
        self._has_odom = True

    def cmd_callback(self, msg):
        """解析并执行指令"""
        raw = msg.data.strip()
        parts = raw.split()
        if not parts:
            return

        cmd = parts[0].upper()

        # ---- 去重: 连发10帧的指令窗口内只处理一次 ----
        if cmd in ('MOVE_ABS', 'ROTATE', 'SELECT_RING', 'QRCODE',
                   'CRANE_EXECUTE', 'CIRCLE_CENTRE', 'MOVE_REL'):
            now = self.get_clock().now().nanoseconds / 1e9
            key = ' '.join(parts)
            last_t = self._last_cmd.get(key, -1.0)
            if now - last_t < self.dedupe_window:
                return
            self._last_cmd[key] = now
            # 清理过旧条目防膨胀
            if len(self._last_cmd) > 200:
                cutoff = now - 2.0
                self._last_cmd = {
                    k: v for k, v in self._last_cmd.items() if v > cutoff
                }

        if not self._has_odom:
            self.get_logger().warn('尚无里程计, 忽略指令: ' + raw)
            return

        try:
            if cmd == 'MOVE_ABS' and len(parts) >= 2:
                zone_id = int(parts[1])
                self._start_nav(zone_id)

            elif cmd == 'MOVE_REL' and len(parts) >= 3:
                fwd_mm, left_mm = float(parts[1]), float(parts[2])
                self._start_rel_move(fwd_mm, left_mm)

            elif cmd == 'CIRCLE_CENTRE' and len(parts) >= 3:
                ox, oy = float(parts[1]), float(parts[2])
                # 死区: 偏移极小 -> 视为已对准, 立即回到位信号
                if math.hypot(ox, oy) < 0.5:
                    self._publish_car_reached()
                    return
                self._start_rel_move(ox, oy)

            elif cmd == 'ROTATE' and len(parts) >= 2:
                angle_deg = float(parts[1])
                self._start_rotate(angle_deg)

            else:
                # SELECT_RING / RAWDATA / CRANE_EXECUTE / QRCODE / LED ...
                # 塔吊与转盘由mock_vision_node处理, 底盘控制器忽略
                pass

        except (ValueError, IndexError) as e:
            self.get_logger().error(f'指令解析错误: {e}, 原始: {raw}')

    # ================================================================
    #                        运动启动
    # ================================================================

    def _start_nav(self, zone_id):
        """启动绝对导航: 转向->直行->转向目标航向"""
        pose = ZONE_POSES.get(zone_id)
        if pose is None:
            self.get_logger().warn(f'未知区域ID: {zone_id}')
            return
        gx, gy, gyaw = pose
        dist = math.hypot(gx - self._x, gy - self._y)
        if dist < self.pos_tol:
            # 已经在目标点 -> 只需对准航向
            self._goal_yaw = gyaw
            self._phase = self.PH_NAV_TURN2
            return
        self._goal = (gx, gy)
        self._goal_yaw = gyaw
        self._phase = self.PH_NAV_TURN1
        self.get_logger().info(
            f'[sim] 导航到区域{zone_id}: ({gx:.2f}, {gy:.2f}, '
            f'{math.degrees(gyaw):.0f}deg)'
        )

    def _start_rel_move(self, fwd_mm, left_mm):
        """启动相对移动: 目标点 = 当前位姿 + 车体偏移"""
        c, s = math.cos(self._yaw), math.sin(self._yaw)
        f, l = fwd_mm / 1000.0, left_mm / 1000.0
        gx = self._x + f * c - l * s
        gy = self._y + f * s + l * c
        self._rel_goal = (gx, gy)
        self._phase = self.PH_REL_DRIVE

    def _start_rotate(self, angle_deg):
        """启动原地旋转 (相对角度)"""
        self._goal_yaw = wrap_angle(self._yaw + math.radians(angle_deg))
        self._phase = self.PH_ROTATE

    # ================================================================
    #                        控制循环
    # ================================================================

    def control_tick(self):
        """30Hz控制循环: 按当前阶段计算cmd_vel"""
        twist = Twist()

        if self._phase == self.PH_IDLE:
            self.pub_cmd_vel.publish(twist)
            return

        if not self._has_odom:
            self.pub_cmd_vel.publish(twist)
            return

        if self._phase == self.PH_NAV_TURN1:
            # 转向目标点方位
            bearing = math.atan2(
                self._goal[1] - self._y, self._goal[0] - self._x
            )
            err = wrap_angle(bearing - self._yaw)
            if abs(err) < math.radians(3.0):
                self._phase = self.PH_NAV_DRIVE
            else:
                twist.angular.z = self._clamp_w(self.k_w * err)

        elif self._phase == self.PH_NAV_DRIVE:
            dx = self._goal[0] - self._x
            dy = self._goal[1] - self._y
            dist = math.hypot(dx, dy)
            if dist < self.pos_tol:
                self._phase = self.PH_NAV_TURN2
            else:
                # 边走边修正航向, 大偏差时减速
                bearing = math.atan2(dy, dx)
                err = wrap_angle(bearing - self._yaw)
                v = min(self.v_max, self.k_v * dist)
                if abs(err) > math.radians(20.0):
                    v *= 0.3
                twist.linear.x = v
                twist.angular.z = self._clamp_w(self.k_w * err)

        elif self._phase == self.PH_NAV_TURN2:
            err = wrap_angle(self._goal_yaw - self._yaw)
            if abs(err) < self.yaw_tol:
                self._phase = self.PH_IDLE
                self._publish_car_reached()
                self.get_logger().info('[sim] 导航到位')
            else:
                twist.angular.z = self._clamp_w(self.k_w * err)

        elif self._phase == self.PH_REL_DRIVE:
            # 全向相对移动: 误差分解到车体系, 航向保持
            dx = self._rel_goal[0] - self._x
            dy = self._rel_goal[1] - self._y
            dist = math.hypot(dx, dy)
            if dist < 0.004:
                self._phase = self.PH_IDLE
                self._publish_car_reached()
            else:
                c, s = math.cos(self._yaw), math.sin(self._yaw)
                err_fwd = dx * c + dy * s
                err_left = -dx * s + dy * c
                twist.linear.x = self._clamp_v(self.k_rel * err_fwd)
                twist.linear.y = self._clamp_v(self.k_rel * err_left)

        elif self._phase == self.PH_ROTATE:
            err = wrap_angle(self._goal_yaw - self._yaw)
            if abs(err) < math.radians(1.0):
                self._phase = self.PH_IDLE
                self._publish_rotate_reached()
                self.get_logger().info('[sim] 旋转到位')
            else:
                twist.angular.z = self._clamp_w(self.k_w * err)

        self.pub_cmd_vel.publish(twist)

    def _clamp_v(self, v):
        return max(-self.v_max, min(self.v_max, v))

    def _clamp_w(self, w):
        return max(-self.w_max, min(self.w_max, w))

    # ================================================================
    #                        反馈发布
    # ================================================================

    def _publish_car_reached(self):
        msg = Bool()
        msg.data = True
        self.pub_car_reached.publish(msg)

    def _publish_rotate_reached(self):
        msg = Bool()
        msg.data = True
        self.pub_rotate_reached.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimMotionController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
