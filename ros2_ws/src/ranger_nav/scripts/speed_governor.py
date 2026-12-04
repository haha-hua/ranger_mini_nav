#!/usr/bin/env python3
"""通用速度调节器 (Clearance + TTC Speed Governor).

不针对任何特定走廊宽度/场景, 只依据三个物理量连续地给 Nav2 下发 /speed_limit:

1. 沿"预测行驶弧线"的前向可用距离 d (而不是只看车头正前方的直线盒子):
   以当前轮速里程计的曲率 kappa = wz / vx 外推车体扫掠走廊, 同时取直行走廊, 两者取最小;
   转弯时自然看向弯道内侧, 直行时看正前方.
2. 障碍物的接近速度 v_obs (迎面走来的人 > 0, 静止障碍 = 0, 同向远离 < 0 截断为 0):
   由前向距离的时间差分减去自车速度估计, 再低通滤波.
   所需停车距离 d_req(v) = d0 + (v + v_obs) * t_r + v^2 / (2 * a_brake)
   反解出允许的最大速度 v_front.
3. 车身两侧最小横向净空 c_side: 净空越小速度越低, 连续线性插值.
   另加横向加速度约束 v <= sqrt(a_lat / |kappa|).

最终 speed_limit = clamp(min(v_front, v_side, v_curve), v_min, v_max).
v_min 为精细机动档 (窄道/T字口/近障碍时 MPPI 的约束与此前已验证配置完全一致),
v_max 为空旷环境巡航档. 车尾后方的点云 (x < 车尾) 不参与计算, 后方跟随的人/点云不会拖慢前进.
倒车期间直接锁定 v_min.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


class SpeedGovernor(Node):

    def __init__(self):
        super().__init__('speed_governor')
        p = self.declare_parameter
        p('scan_topic', '/scan')
        p('odom_topic', '/odom')
        p('speed_limit_topic', '/speed_limit')
        p('base_frame', 'base_link')
        p('lidar_x', 0.21)               # 雷达相对 base_link 的前向偏移 (m)
        p('front_x', 0.37)               # 车头到 base_link 中心 (实测车长 0.74m / 2)
        p('rear_x', -0.37)               # 车尾到 base_link 中心 (m)
        p('half_width', 0.25)            # 1:1 对齐真实车体半宽 (实测车宽 0.50m / 2), 精准衡量侧面真实净空
        p('lateral_margin', 0.04)        # 前向扫掠走廊额外横向余量 (m)
        p('v_narrow', 0.30)              # 极窄双侧通道平稳通行档 (m/s): 兼顾充足转向角速度与纠偏余量
        p('v_dodge', 0.45)               # 单侧障碍/宽弯绕行机动下限 (m/s), 宽裕弯口干脆顺畅过弯
        p('v_min', 0.50)                 # 标准机动档 (m/s)
        p('v_max', 0.96)                 # 空旷巡航档 (m/s)
        p('brake_decel', 0.75)           # 舒适制动减速度 (m/s^2)
        p('reaction_time', 0.65)         # 感知+规划+执行总反应时间 (s)
        p('obstacle_reaction_time', 1.1) # 动态障碍物接近速度的预留时间 (s)
        p('stop_buffer', 0.45)           # 近距制动缓冲距离 (m): 避免原 0.95m 把室内正常弯口对侧墙全锁死最低速
        p('side_clear_narrow', 0.04)     # 单侧净空 <= 4cm (通道 <= 58cm) 降入 v_narrow
        p('side_clear_low', 0.12)        # 单侧净空 = 12cm (通道 ~74cm) -> v_min
        p('side_clear_high', 0.35)       # 单侧净空 >= 35cm (通道 >= 1.2m) -> v_max
        p('lateral_accel_max', 0.8)      # 最大横向加速度 (m/s^2)
        p('lookahead', 5.0)              # 前向扫描距离 (m)
        p('rise_rate', 0.35)             # 每帧向上逼近目标速度的比例 (下降立即生效)

        g = lambda n: self.get_parameter(n).value
        self.base_frame = g('base_frame')
        self.lidar_x = float(g('lidar_x'))
        self.front_x = float(g('front_x'))
        self.rear_x = float(g('rear_x'))
        self.half_w = float(g('half_width'))
        self.corridor_half = self.half_w + float(g('lateral_margin'))
        self.v_narrow = float(g('v_narrow'))
        self.v_dodge = float(g('v_dodge'))
        self.v_min = float(g('v_min'))
        self.v_max = float(g('v_max'))
        self.a_brake = float(g('brake_decel'))
        self.t_r = float(g('reaction_time'))
        self.t_obs = float(g('obstacle_reaction_time'))
        self.d0 = float(g('stop_buffer'))
        self.c_narrow = float(g('side_clear_narrow'))
        self.c_low = float(g('side_clear_low'))
        self.c_high = float(g('side_clear_high'))
        self.a_lat = float(g('lateral_accel_max'))
        self.lookahead = float(g('lookahead'))
        self.rise = float(g('rise_rate'))

        self.vx = 0.0
        self.wz = 0.0
        self.last_reverse_t = -10.0
        self.prev_d = None
        self.prev_t = None
        self.v_obs = 0.0
        self.limit = self.v_min
        self.last_pub_val = -1.0
        self.last_pub_t = 0.0
        self._trig = None

        self.pub = self.create_publisher(SpeedLimit, g('speed_limit_topic'), 10)
        self.create_subscription(Odometry, g('odom_topic'), self.odom_cb, 20)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 20)
        self.create_subscription(Twist, '/cmd_vel_nav', self.cmd_cb, 20)
        self.create_subscription(LaserScan, g('scan_topic'), self.scan_cb, qos_profile_sensor_data)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom_cb(self, msg: Odometry):
        self.vx = float(msg.twist.twist.linear.x)
        self.wz = float(msg.twist.twist.angular.z)

    def cmd_cb(self, msg: Twist):
        if msg.linear.x < -0.02:
            self.last_reverse_t = self.now_s()

    # ---------------------------------------------------------------- geometry
    def _arc_front_distance(self, x, y, kappa):
        """沿曲率 kappa 的扫掠走廊, 返回从车头起算的最近障碍弧长 (无障碍返回 lookahead)."""
        if abs(kappa) < 1e-3:
            m = (x > self.front_x) & (np.abs(y) <= self.corridor_half)
            return float(np.min(x[m]) - self.front_x) if np.any(m) else self.lookahead
        R = 1.0 / kappa
        dy = y - R
        rho = np.hypot(x, dy)
        lateral = np.abs(rho - abs(R))
        # 弧上转角 (从车体中心 (0,0) 起算, 沿行驶方向为正)
        ang = np.arctan2(x, -dy * np.sign(R))
        s = abs(R) * ang
        m = (lateral <= self.corridor_half) & (s > self.front_x) & (ang > 0.0) & (ang < math.pi)
        return float(np.min(s[m]) - self.front_x) if np.any(m) else self.lookahead

    def _v_from_distance(self, d):
        """反解 d = d0 + (v + v_obs) * t_r_eff + v^2/(2a) 的最大 v."""
        d_avail = d - self.d0 - self.v_obs * self.t_obs
        if d_avail <= 0.0:
            return 0.0
        a, t = self.a_brake, self.t_r
        return a * (-t + math.sqrt(t * t + 2.0 * d_avail / a))

    # ---------------------------------------------------------------- main
    def scan_cb(self, msg: LaserScan):
        t_now = self.now_s()
        if (t_now - self.last_reverse_t) < 0.45 or self.vx < -0.02:
            # 倒车期间绝不把窄道限速突然拉高回 v_min (避免 0.28 <-> 0.46 震荡)
            self._publish(min(self.limit, self.v_narrow), t_now, msg.header.stamp, immediate=True)
            return

        n = len(msg.ranges)
        if n == 0:
            return
        key = (n, msg.angle_min, msg.angle_increment)
        if self._trig is None or self._trig[0] != key:
            ang = msg.angle_min + np.arange(n, dtype=np.float32) * msg.angle_increment
            self._trig = (key, np.cos(ang), np.sin(ang))
        _, ca, sa = self._trig

        r = np.asarray(msg.ranges, dtype=np.float32)
        valid = np.isfinite(r) & (r >= msg.range_min) & (r <= self.lookahead + 1.0)
        if not np.any(valid):
            self._publish(self.v_max, t_now, msg.header.stamp)
            return
        x = r[valid] * ca[valid] + self.lidar_x
        y = r[valid] * sa[valid]
        # 车尾后方的点云不影响前进速度
        keep = x > self.rear_x
        x, y = x[keep], y[keep]

        # 1) 横向净空: 左右分测，区分“双侧受限的真窄道”与“宽廊单侧绕行/迎面行人”
        #    只看车身侧翼及车头前 0.55m，避免把 1.2m 前方迎面走来的行人误判成贴身窄墙把速度锁死在 0.18 m/s
        side_x = (x >= self.rear_x) & (x <= self.front_x + 0.55)
        y_min_side = max(0.05, self.half_w - 0.04)
        left_mask = side_x & (y >= y_min_side)
        right_mask = side_x & (y <= -y_min_side)
        c_left = float(np.percentile(y[left_mask], 5) - self.half_w) if np.sum(left_mask) >= 3 else (
            float(np.min(y[left_mask]) - self.half_w) if np.any(left_mask) else 1.0)
        c_right = float(np.percentile(-y[right_mask], 5) - self.half_w) if np.sum(right_mask) >= 3 else (
            float(np.min(-y[right_mask]) - self.half_w) if np.any(right_mask) else 1.0)
        c_side = min(c_left, c_right)
        c_total = max(0.0, c_left) + max(0.0, c_right)

        if c_total <= 2.0 * self.c_low and c_side <= self.c_low:
            # 双侧均受限的真实窄道 (如 72~90cm 通道): 平滑降至极窄慢速档 v_narrow
            ratio_n = min(1.0, max(0.0, (c_side - self.c_narrow) / max(1e-3, self.c_low - self.c_narrow)))
            v_side = self.v_narrow + (self.v_min - self.v_narrow) * ratio_n
            v_floor = v_side
        elif c_side <= self.c_low:
            # 仅单侧贴近、另一侧留有绕行空间 (如 2m 走廊遇到迎面行人): 保持 >= v_dodge 以保留足够阿克曼角速度避让
            ratio_d = min(1.0, max(0.0, (c_side - self.c_narrow) / max(1e-3, self.c_low - self.c_narrow)))
            v_side = self.v_dodge + (self.v_min - self.v_dodge) * ratio_d
            v_floor = self.v_dodge
        else:
            ratio = min(1.0, max(0.0, (c_side - self.c_low) / (self.c_high - self.c_low)))
            v_side = self.v_min + (self.v_max - self.v_min) * ratio
            v_floor = self.v_min

        # 2) 前向可用距离: 直行走廊与当前曲率弧线走廊取最小
        kappa = 0.0
        if self.vx > 0.15:
            kappa = max(-2.0, min(2.0, self.wz / self.vx))
        d_front = min(self._arc_front_distance(x, y, 0.0),
                      self._arc_front_distance(x, y, kappa))

        # 3) 障碍物接近速度估计 (迎面而来为正), 使用激光时间戳差分
        t_scan = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.prev_d is not None and d_front < self.lookahead - 0.05 and self.prev_d < self.lookahead - 0.05:
            dt = t_scan - self.prev_t
            if 0.02 < dt < 0.5:
                closing = -(d_front - self.prev_d) / dt - max(0.0, self.vx)
                closing = max(0.0, min(1.5, closing))
                self.v_obs += 0.35 * (closing - self.v_obs)
        else:
            self.v_obs *= 0.7
        self.prev_d, self.prev_t = d_front, t_scan

        v_front = self._v_from_distance(d_front)
        v_curve = math.sqrt(self.a_lat / abs(kappa)) if abs(kappa) > 1e-3 else self.v_max

        target = max(v_floor, min(self.v_max, v_side, v_front, v_curve))
        self._publish(target, t_now, msg.header.stamp)

    def _publish(self, target, t_now, stamp, immediate=False):
        if target < self.limit or immediate:
            self.limit = target
        else:
            self.limit += self.rise * (target - self.limit)
        if abs(self.limit - self.last_pub_val) >= 0.015 or (t_now - self.last_pub_t) >= 0.8:
            sl = SpeedLimit()
            sl.header.stamp = stamp
            sl.header.frame_id = self.base_frame
            sl.percentage = False
            sl.speed_limit = float(self.limit)
            self.pub.publish(sl)
            self.last_pub_val = self.limit
            self.last_pub_t = t_now


def main(args=None):
    rclpy.init(args=args)
    node = SpeedGovernor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
