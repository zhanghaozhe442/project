#!/usr/bin/env python3
"""
底盘巡检测试节点 - 只测底盘, 不带视觉/转盘/塔吊/任务管理

按 route 顺序(默认 0->1->2->3->4)逐段发 MOVE_ABS 导航指令,
等待 car_reached 到位反馈, 记录每段耗时与到达误差, 每圈打印汇总。
用来单独验证 sim_chassis_2d + sim_motion_controller 的导航能力。

接口与真机一致:
  发布 /serial_bridge/cmd          (String, "MOVE_ABS n", 连发10帧防丢包)
  订阅 /serial_bridge/car_reached  (Bool)
  订阅 /sim/odom                   (统计到达误差用)

用法:
  ros2 launch agv_vision chassis_test.launch.py
  ros2 launch agv_vision chassis_test.launch.py loops:=3   # 巡3圈
  ros2 launch agv_vision chassis_test.launch.py loops:=0   # 无限循环
"""

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Bool

from agv_vision.sim_world import ZONE_POSES, ZONE_NAMES, wrap_angle


class ChassisPatrolNode(Node):
    """底盘巡检测试: 按路线发MOVE_ABS, 等car_reached, 统计耗时与误差"""

    # 内部状态
    ST_WAIT_ODOM = 'wait_odom'       # 等里程计就绪
    ST_SEND = 'send'                 # 发送本段导航指令
    ST_WAIT_REACHED = 'wait_reached'  # 等到位反馈
    ST_DWELL = 'dwell'               # 到点后停留
    ST_DONE = 'done'                 # 全部完成

    def __init__(self):
        super().__init__('chassis_patrol')

        # 参数
        self.declare_parameter('route', [0, 1, 2, 3, 4])  # 巡检顺序(区域ID)
        self.declare_parameter('loops', 1)                # 圈数, 0=无限
        self.declare_parameter('leg_timeout_sec', 60.0)   # 单段超时
        self.declare_parameter('dwell_sec', 1.0)          # 每站停留
        self.declare_parameter('burst_frames', 10)        # MOVE_ABS连发帧数
        self.declare_parameter('wait_odom', True)         # 等待里程计就绪(真机无/sim/odom时可关)

        self.route = self.get_parameter('route').value
        self.loops = self.get_parameter('loops').value
        self.leg_timeout = self.get_parameter('leg_timeout_sec').value
        self.dwell_sec = self.get_parameter('dwell_sec').value
        self.burst_frames = self.get_parameter('burst_frames').value
        self.wait_odom = self.get_parameter('wait_odom').value

        # route里出现未知区域ID -> 直接报错, 别跑一半才发现
        for z in self.route:
            if z not in ZONE_POSES:
                raise ValueError(f'route含未知区域ID: {z}')

        # 运行状态
        self._state = self.ST_WAIT_ODOM if self.wait_odom else self.ST_SEND
        self._leg_idx = 0          # route当前下标
        self._loop_cnt = 0         # 已完成圈数
        self._reached_cnt = 0      # car_reached累计计数
        self._reached_snap = 0     # 发指令时的计数快照(只认新增的到位信号)
        self._leg_start = 0.0
        self._dwell_start = 0.0
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._has_odom = False
        self._results = []         # 每段结果 (zone, 耗时, 位置误差, 航向误差, 成功?)

        # 话题
        self.pub_cmd = self.create_publisher(
            String, '/serial_bridge/cmd', 10
        )
        self.create_subscription(
            Bool, '/serial_bridge/car_reached', self._reached_cb, 10
        )
        self.create_subscription(
            Odometry, '/sim/odom', self._odom_cb, 10
        )

        self.create_timer(0.1, self._tick)

        loops_desc = 'infinite' if self.loops == 0 else str(self.loops)
        self.get_logger().info(
            f'底盘巡检测试启动: route={self.route} loops={loops_desc}'
        )

    # ================================================================
    #                           回调
    # ================================================================

    def _reached_cb(self, _msg):
        self._reached_cnt += 1

    def _odom_cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self._x, self._y = p.x, p.y
        self._yaw = math.atan2(siny, cosy)
        self._has_odom = True

    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    # ================================================================
    #                          主循环
    # ================================================================

    def _tick(self):
        if self._state == self.ST_WAIT_ODOM:
            if self._has_odom:
                self._state = self.ST_SEND
            return

        if self._state == self.ST_SEND:
            zone = self.route[self._leg_idx]
            # 连发多帧防丢包 (与真机serial_bridge重发策略一致,
            # 控制器侧0.4s窗口去重, 只会执行一次)
            for _ in range(self.burst_frames):
                cmd = String()
                cmd.data = f'MOVE_ABS {zone}'
                self.pub_cmd.publish(cmd)
            self._reached_snap = self._reached_cnt
            self._leg_start = self._now()
            self._state = self.ST_WAIT_REACHED
            self.get_logger().info(
                f'段 {self._leg_idx + 1}/{len(self.route)}: '
                f'-> 区域{zone} ({ZONE_NAMES[zone]})'
            )
            return

        if self._state == self.ST_WAIT_REACHED:
            zone = self.route[self._leg_idx]
            if self._reached_cnt > self._reached_snap:
                elapsed = self._now() - self._leg_start
                pos_err, yaw_err = self._arrival_error(zone)
                self.get_logger().info(
                    f'  区域{zone}到位: 耗时{elapsed:.1f}s, '
                    f'位置误差{pos_err * 1000:.0f}mm, '
                    f'航向误差{yaw_err:.1f}deg'
                )
                self._results.append(
                    (zone, elapsed, pos_err, yaw_err, True)
                )
                self._dwell_start = self._now()
                self._state = self.ST_DWELL
            elif self._now() - self._leg_start > self.leg_timeout:
                self.get_logger().error(
                    f'  区域{zone}导航超时({self.leg_timeout:.0f}s), 跳过'
                )
                self._results.append(
                    (zone, self.leg_timeout, float('nan'),
                     float('nan'), False)
                )
                self._dwell_start = self._now()
                self._state = self.ST_DWELL
            return

        if self._state == self.ST_DWELL:
            if self._now() - self._dwell_start < self.dwell_sec:
                return
            self._leg_idx += 1
            if self._leg_idx >= len(self.route):
                self._leg_idx = 0
                self._loop_cnt += 1
                self._print_loop_summary()
                if self.loops != 0 and self._loop_cnt >= self.loops:
                    self._state = self.ST_DONE
                    self.get_logger().info(
                        '巡检测试全部完成, 节点保持运行, Ctrl+C退出'
                    )
                    return
            self._state = self.ST_SEND
            return

        # ST_DONE: 空转 (保持launch存活, pygame窗口不关)

    # ================================================================
    #                          统计输出
    # ================================================================

    def _arrival_error(self, zone):
        """当前里程计位姿 vs 区域目标位姿 的误差 (无odom时返回NaN)"""
        if not self._has_odom:
            return float('nan'), float('nan')
        gx, gy, gyaw = ZONE_POSES[zone]
        pos_err = math.hypot(self._x - gx, self._y - gy)
        yaw_err = math.degrees(wrap_angle(self._yaw - gyaw))
        return pos_err, yaw_err

    def _print_loop_summary(self):
        lines = [f'--- 第{self._loop_cnt}圈完成 ---']
        ok_cnt = 0
        recent = self._results[-len(self.route):]
        for zone, elapsed, perr, yerr, ok in recent:
            if ok:
                ok_cnt += 1
                lines.append(
                    f'  区域{zone}({ZONE_NAMES[zone]:8s}) OK   '
                    f'{elapsed:5.1f}s  pos_err={perr * 1000:4.0f}mm  '
                    f'yaw_err={yerr:5.1f}deg'
                )
            else:
                lines.append(
                    f'  区域{zone}({ZONE_NAMES[zone]:8s}) FAIL 超时'
                )
        lines.append(f'  成功 {ok_cnt}/{len(self.route)}')
        self.get_logger().info('\n'.join(lines))


def main(args=None):
    rclpy.init(args=args)
    node = ChassisPatrolNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
