#!/usr/bin/env python3
"""动态障碍物 (行人) 运动预测器 Dynamic Obstacle Predictor.

通用思路: 代价地图只反映"此刻"障碍物在哪, 而人是会走的. 若只按静止障碍处理,
迎面走来的人会让规划器"恰好来得及"的绕行变成"来不及"; 横穿的人会被从前面抢道.

本节点:
  1. 在 /scan 中按相邻点间距聚类, 只保留尺寸像人的小目标 (墙/大物体不处理);
  2. 跨帧最近邻关联, 用滑动窗口 (约 0.6s) 位移估计速度, 并要求持续一致地移动,
     抑制静止物体因视角变化造成的轮廓抖动误判;
  3. 预测时域不是固定值, 而是"车与该目标相遇所需时间" t_meet
     = 距离 / (自车速度 + 目标朝车的接近速度), 限制在 [0.8, 3.5] s:
     迎面走来的人 -> 在更远处就标出他将经过的走廊, 规划器提早选边绕行;
     横穿的人 -> 标出他到车到达时将走过的路, 规划器自然从他身后通过;
  4. 合成一帧虚拟激光 /scan_predicted (base_link 坐标系), 接入 local/global costmap 的
     独立 dynamic_layer: 每帧整片清空再重画, 预测痕迹是瞬态的, 人走了立刻消失.
静止物体 (墙/柜子/站着的人) 不产生预测; 车尾后方的目标不做预测; 原地旋转时暂停预测.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


class Track:
    __slots__ = ('x', 'y', 'vx', 'vy', 'r', 'age', 'miss', 't', 'hist')

    def __init__(self, x, y, r, t):
        self.x, self.y, self.r, self.t = x, y, r, t
        self.vx = self.vy = 0.0
        self.age = 1
        self.miss = 0
        self.hist = [(t, x, y)]


class DynamicObstaclePredictor(Node):

    def __init__(self):
        super().__init__('dynamic_obstacle_predictor')
        p = self.declare_parameter
        p('scan_topic', '/scan')
        p('odom_topic', '/odom')
        p('output_topic', '/scan_predicted')
        p('base_frame', 'base_link')
        p('lidar_x', 0.21)
        p('max_range', 6.0)
        p('cluster_gap', 0.15)          # 相邻点距离大于此值即断开聚类 (m)
        p('max_cluster_extent', 0.9)    # 大于此尺寸视为墙/大物体, 不预测 (m)
        p('min_cluster_points', 4)
        p('assoc_gate', 0.35)           # 帧间关联门限 (m), 收紧以防相邻桌腿间跳连
        p('min_speed', 0.28)            # 速度低于此值视为静止 (m/s)
        p('min_track_age', 6)           # 至少连续跟踪帧数 (~0.6s @10Hz)
        p('velocity_window', 0.7)       # 速度估计滑动窗口 (s)
        p('min_vel_dt', 0.40)           # 速度估计最小观测跨度 (s), 抑制单帧抖动产生假高速
        p('min_net_displacement', 0.20) # 窗口内最小净位移 (m), 彻底滤除静止桌腿/门框原地微抖
        p('min_straightness', 0.78)     # 净位移/累计路程比值下限, 过滤来回振荡噪点, 仅放行一致定向移动目标
        p('min_horizon', 0.8)           # 预测时域下限 (s)
        p('max_horizon', 3.0)           # 预测时域上限 (s)
        p('rear_ignore_x', -0.30)       # base_link x 小于此值 (车尾后方) 的目标不预测
        p('verbose', False)
        g = lambda n: self.get_parameter(n).value
        self.base_frame = g('base_frame')
        self.lidar_x = float(g('lidar_x'))
        self.max_range = float(g('max_range'))
        self.gap = float(g('cluster_gap'))
        self.max_ext = float(g('max_cluster_extent'))
        self.min_pts = int(g('min_cluster_points'))
        self.gate = float(g('assoc_gate'))
        self.min_speed = float(g('min_speed'))
        self.min_age = int(g('min_track_age'))
        self.win = float(g('velocity_window'))
        self.min_vel_dt = float(g('min_vel_dt'))
        self.min_net_disp = float(g('min_net_displacement'))
        self.min_straightness = float(g('min_straightness'))
        self.h_min = float(g('min_horizon'))
        self.h_max = float(g('max_horizon'))
        self.rear_x = float(g('rear_ignore_x'))
        self.verbose = bool(g('verbose'))

        self.pose_buf = []  # [(stamp_s, x, y, yaw)] for interpolation at scan stamp
        self.vx_robot = 0.0
        self.wz = 0.0
        self.tracks = []
        self._trig = None
        self.pub = self.create_publisher(LaserScan, g('output_topic'), 10)
        self.create_subscription(Odometry, g('odom_topic'), self.odom_cb, 30)
        self.create_subscription(LaserScan, g('scan_topic'), self.scan_cb, qos_profile_sensor_data)

    # ------------------------------------------------------------------ inputs
    def odom_cb(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.vx_robot = float(m.twist.twist.linear.x)
        self.wz = float(m.twist.twist.angular.z)
        ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.pose_buf.append((ts, m.pose.pose.position.x, m.pose.pose.position.y, yaw))
        if len(self.pose_buf) > 40:
            self.pose_buf = self.pose_buf[-40:]

    def _pose_at(self, t):
        """自车在激光时间戳 t 时刻的位姿 (线性插值); 找不到足够近的位姿返回 None."""
        buf = self.pose_buf
        if not buf:
            return None
        for i in range(len(buf) - 1, 0, -1):
            t0, t1 = buf[i - 1][0], buf[i][0]
            if t0 <= t <= t1 and t1 - t0 < 0.3:
                a = (t - t0) / max(1e-6, t1 - t0)
                x0, y0, h0 = buf[i - 1][1:]
                x1, y1, h1 = buf[i][1:]
                dh = math.atan2(math.sin(h1 - h0), math.cos(h1 - h0))
                return (x0 + a * (x1 - x0), y0 + a * (y1 - y0), h0 + a * dh)
        best = min(buf, key=lambda b: abs(b[0] - t))
        return best[1:] if abs(best[0] - t) < 0.12 else None

    def _clusters(self, r, valid, xb_all, yb_all):
        """在完整光束数组上聚类, 只返回"独立于背景的紧凑小目标" [(cx, cy, radius)].

        判据 (避免把墙体被稀疏采样切出的碎片误当成行人):
          - 尺寸 <= max_cluster_extent, 点数 >= min_cluster_points;
          - 两端相邻光束必须明显更远 (> 0.35m) 或无回波: 目标"站在背景前面",
            而墙体碎片的相邻光束沿墙连续, 距离只差一点点.
        """
        n = len(r)
        idx = np.flatnonzero(valid)
        if len(idx) == 0:
            return []
        xs, ys = xb_all[idx], yb_all[idx]
        d = np.hypot(np.diff(xs), np.diff(ys))
        breaks = np.flatnonzero((d > self.gap) | (np.diff(idx) > 1)) + 1
        far = lambda j: (not np.isfinite(r[j])) or r[j] < 0.05
        out = []
        for seg in np.split(np.arange(len(idx)), breaks):
            if len(seg) < self.min_pts:
                continue
            px, py = xs[seg], ys[seg]
            ext = math.hypot(px.max() - px.min(), py.max() - py.min())
            if ext > self.max_ext:
                continue
            i0, i1 = idx[seg[0]], idx[seg[-1]]
            jl, jr = (i0 - 1) % n, (i1 + 1) % n
            left_ok = far(jl) or (r[jl] - r[i0] > 0.35)
            right_ok = far(jr) or (r[jr] - r[i1] > 0.35)
            if not (left_ok and right_ok):
                continue
            out.append((float(px.mean()), float(py.mean()), max(0.18, 0.5 * ext)))
        return out

    # ------------------------------------------------------------------ main
    def scan_cb(self, msg: LaserScan):
        n = len(msg.ranges)
        if not self.pose_buf or n == 0:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pose = self._pose_at(t)
        # 原地快速旋转时激光与位姿的微小时间差会让墙体"看起来在动", 此时不更新跟踪、不输出预测
        if abs(self.wz) > 0.6:
            self.tracks = []
            self._publish(msg, np.full(n, np.inf, dtype=np.float32))
            return
        if pose is None:
            self._publish(msg, np.full(n, np.inf, dtype=np.float32))
            return
        bx, by, byaw = pose
        c, s = math.cos(byaw), math.sin(byaw)

        key = (n, msg.angle_min, msg.angle_increment)
        if self._trig is None or self._trig[0] != key:
            ang = msg.angle_min + np.arange(n, dtype=np.float64) * msg.angle_increment
            self._trig = (key, np.cos(ang), np.sin(ang))
        _, ca, sa = self._trig
        r = np.asarray(msg.ranges, dtype=np.float64)
        with np.errstate(invalid='ignore'):
            valid = np.isfinite(r) & (r >= msg.range_min) & (r <= self.max_range)
        r_safe = np.where(np.isfinite(r), r, 0.0)
        xb_all = r_safe * ca + self.lidar_x
        yb_all = r_safe * sa
        dets = [(bx + c * cx - s * cy, by + s * cx + c * cy, cr)
                for cx, cy, cr in self._clusters(r, valid, xb_all, yb_all)]

        # ---- 关联: 用上一帧速度外推后找最近检测
        used = set()
        for tr in self.tracks:
            dt = t - tr.t
            if dt <= 0.0 or dt > 0.6:
                tr.miss += 1
                continue
            px, py = tr.x + tr.vx * dt, tr.y + tr.vy * dt
            best, bi = self.gate, -1
            for i, (dx, dy, _) in enumerate(dets):
                if i in used:
                    continue
                dd = math.hypot(dx - px, dy - py)
                if dd < best:
                    best, bi = dd, i
            if bi < 0:
                tr.miss += 1
                continue
            used.add(bi)
            dx, dy, dr = dets[bi]
            tr.x, tr.y, tr.t = dx, dy, t
            tr.r = 0.7 * tr.r + 0.3 * dr
            tr.hist.append((t, dx, dy))
            while len(tr.hist) > 2 and t - tr.hist[0][0] > self.win:
                tr.hist.pop(0)
            t0, x0, y0 = tr.hist[0]
            if t - t0 >= self.min_vel_dt:
                tr.vx, tr.vy = (dx - x0) / (t - t0), (dy - y0) / (t - t0)
            else:
                tr.vx, tr.vy = 0.0, 0.0
            tr.age += 1
            tr.miss = 0
        for i, (dx, dy, dr) in enumerate(dets):
            if i not in used:
                self.tracks.append(Track(dx, dy, dr, t))
        self.tracks = [tr for tr in self.tracks if tr.miss <= 3]

        # ---- 合成预测激光 (base_link 坐标系, inf = 清空)
        out_r = np.full(n, np.inf, dtype=np.float32)
        ang0, inc = msg.angle_min, msg.angle_increment
        v_self = max(0.4, self.vx_robot)
        for tr in self.tracks:
            spd = math.hypot(tr.vx, tr.vy)
            if tr.age < self.min_age or tr.miss > 0 or spd < self.min_speed or spd > 2.5:
                continue
            if len(tr.hist) < 3 or (tr.hist[-1][0] - tr.hist[0][0]) < self.min_vel_dt:
                continue
            net_disp = math.hypot(tr.hist[-1][1] - tr.hist[0][1], tr.hist[-1][2] - tr.hist[0][2])
            if net_disp < self.min_net_disp:
                continue
            path_len = sum(
                math.hypot(tr.hist[k][1] - tr.hist[k - 1][1], tr.hist[k][2] - tr.hist[k - 1][2])
                for k in range(1, len(tr.hist))
            )
            if path_len <= 1e-6 or (net_disp / path_len) < self.min_straightness:
                continue
            rx, ry = tr.x - bx, tr.y - by
            lx, ly = c * rx + s * ry, -s * rx + c * ry
            if lx < self.rear_x:
                continue
            dist = math.hypot(rx, ry)
            # 目标朝自车方向的接近速度分量 (>0 表示在靠近)
            approach = -(tr.vx * rx + tr.vy * ry) / max(1e-3, dist)
            horizon = min(self.h_max, max(self.h_min, dist / (v_self + max(0.0, approach))))
            if self.verbose:
                self.get_logger().info(
                    f'moving obstacle @base({lx:+.2f},{ly:+.2f}) v=({tr.vx:+.2f},{tr.vy:+.2f}) '
                    f'approach={approach:+.2f} horizon={horizon:.1f}s', throttle_duration_sec=1.0)
            steps = max(2, int(math.ceil(horizon / 0.15)))
            for k in range(0, steps + 1):
                tk = min(horizon, k * 0.15)
                wx, wy = tr.x + tr.vx * tk, tr.y + tr.vy * tk
                rx2, ry2 = wx - bx, wy - by
                px, py = c * rx2 + s * ry2, -s * rx2 + c * ry2
                d2 = math.hypot(px, py)
                rad = tr.r
                if (px > -0.42 - rad and px < 0.72 + rad and abs(py) < 0.32 + rad) or d2 <= rad + 0.05 or d2 > self.max_range:
                    continue  # 预留车头前阿克曼起转净空袋 (t=0 真实障碍交由实时局部代价地图处理), 超远忽略
                center = math.atan2(py, px)
                half = math.asin(min(1.0, rad / d2))
                i0 = int(math.floor((center - half - ang0) / inc))
                i1 = int(math.ceil((center + half - ang0) / inc))
                near = d2 - rad
                for i in range(i0, i1 + 1):
                    j = i % n
                    if near < out_r[j]:
                        out_r[j] = near
        self._publish(msg, out_r)

    def _publish(self, msg, ranges):
        sc = LaserScan()
        sc.header.stamp = msg.header.stamp
        sc.header.frame_id = self.base_frame
        sc.angle_min = msg.angle_min
        sc.angle_max = msg.angle_max
        sc.angle_increment = msg.angle_increment
        sc.scan_time = msg.scan_time
        sc.range_min = 0.05
        # range_max 必须远大于 costmap 的 obstacle_max_range: Nav2 会把 inf 替换为 range_max-eps,
        # 若二者接近会在 range_max 处画出一圈假障碍 (幽灵圆环)
        sc.range_max = 25.0
        sc.ranges = ranges.tolist()
        self.pub.publish(sc)


def main(args=None):
    rclpy.init(args=args)
    node = DynamicObstaclePredictor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
