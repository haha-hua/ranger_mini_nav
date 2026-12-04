#!/usr/bin/env python3
"""Goal Safe Projector - 目标点安全守护与可达性智能吸附节点.

当用户在 RViz 中打点或探索算法打点落入障碍物内部（如墙壁、柱子或其膨胀层）导致不可达时，
本节点自动检测并将目标点平移吸附到距离原目标最近的安全可通行边界，使机器人能够顺利到达
障碍物前方的安全位置，避免规划失败和卡死。
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import OccupancyGrid, Odometry
from visualization_msgs.msg import Marker, MarkerArray
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer, TransformListener


def quaternion_from_yaw(yaw):
    return {
        'x': 0.0,
        'y': 0.0,
        'z': math.sin(yaw / 2.0),
        'w': math.cos(yaw / 2.0)
    }


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class GoalSafeProjector(Node):

    def __init__(self):
        super().__init__('goal_safe_projector')

        self.declare_parameter('cost_threshold', 85)         # 代价大于此值视为危险/障碍物
        self.declare_parameter('max_search_radius', 3.0)     # 最大向外吸附搜索半径 (米)
        self.declare_parameter('robot_radius', 0.25)         # 机器人安全包络半径 (实测半宽 0.25m)
        self.declare_parameter('check_footprint_orientation', False)  # 配合 SmacPlannerHybrid 校验矩形目标朝向
        self.declare_parameter('footprint_half_length', 0.37)
        self.declare_parameter('footprint_half_width', 0.25)
        self.declare_parameter('allow_unknown_goals', True)           # 允许未知区探索目标直通给 BT UnknownGoalBranch
        self.declare_parameter('goal_in_topic', '/goal_pose')
        self.declare_parameter('safe_goal_topic', '/goal_pose_safe')

        self.cost_thresh = self.get_parameter('cost_threshold').value
        self.max_radius = self.get_parameter('max_search_radius').value
        self.robot_radius = self.get_parameter('robot_radius').value
        self.check_footprint_orientation = bool(
            self.get_parameter('check_footprint_orientation').value)
        self.half_length = float(self.get_parameter('footprint_half_length').value)
        self.half_width = float(self.get_parameter('footprint_half_width').value)
        self.allow_unknown_goals = bool(self.get_parameter('allow_unknown_goals').value)
        self._fp_sample_cache = None

        self.costmap = None
        self.map_info = None
        self.is_inflated_costmap = False
        self.latest_odom = None

        # TF 监听器
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 订阅小车里程计作为备用位姿获取
        self.create_subscription(
            Odometry,
            '/odom',
            self.odom_cb,
            10)

        # Transient Local QoS 适用于 /map 与代价地图
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        volatile_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )

        # 订阅代价地图 (优先全局代价地图，兼容普通栅格地图)
        self.create_subscription(
            OccupancyGrid,
            '/global_costmap/costmap',
            self.costmap_cb,
            volatile_qos)
        self.create_subscription(
            OccupancyGrid,
            '/global_costmap/costmap',
            self.costmap_cb,
            map_qos)
        self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_cb,
            map_qos)

        # 订阅 RViz 或探索模块发出的原始目标点
        goal_topic = self.get_parameter('goal_in_topic').value
        self.create_subscription(
            PoseStamped,
            goal_topic,
            self.goal_cb,
            10)

        # 发布修正后的安全目标与可视化标记
        safe_topic = self.get_parameter('safe_goal_topic').value
        self.safe_goal_pub = self.create_publisher(PoseStamped, safe_topic, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/goal_projection_markers', 10)

        # Action 客户端：用于在检测到不可达时立即发送安全目标抢占原目标
        self.nav_action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.get_logger().info('Goal Safe Projector (目标安全守护节点) 已就绪！')

    def odom_cb(self, msg: Odometry):
        self.latest_odom = msg

    def costmap_cb(self, msg: OccupancyGrid):
        if not self.is_inflated_costmap:
            self.get_logger().info('成功接收到全局代价地图 (/global_costmap/costmap)！')
        self.costmap = msg
        self.map_info = msg.info
        self.is_inflated_costmap = True

    def map_cb(self, msg: OccupancyGrid):
        if self.costmap is None:
            if self.map_info is None:
                self.get_logger().info('成功接收到静态/SLAM地图 (/map)！')
            self.costmap = msg
            self.map_info = msg.info
            self.is_inflated_costmap = False

    def get_robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            return (t.transform.translation.x, t.transform.translation.y)
        except Exception:
            if self.latest_odom is not None:
                p = self.latest_odom.pose.pose.position
                return (p.x, p.y)
            return None

    def world_to_map(self, x, y):
        if self.map_info is None:
            return None, None
        res = self.map_info.resolution
        ox = self.map_info.origin.position.x
        oy = self.map_info.origin.position.y
        mx = int((x - ox) / res)
        my = int((y - oy) / res)
        if 0 <= mx < self.map_info.width and 0 <= my < self.map_info.height:
            return mx, my
        return None, None

    def map_to_world(self, mx, my):
        if self.map_info is None:
            return 0.0, 0.0
        res = self.map_info.resolution
        ox = self.map_info.origin.position.x
        oy = self.map_info.origin.position.y
        return ox + (mx + 0.5) * res, oy + (my + 0.5) * res

    def get_cost(self, mx, my):
        if self.costmap is None or mx is None or my is None:
            return 255
        idx = my * self.map_info.width + mx
        if 0 <= idx < len(self.costmap.data):
            val = self.costmap.data[idx]
            if val < 0:
                return -1  # 未知区域
            return val
        return 255

    def is_circle_free(self, cx, cy, radius_m):
        """检查以 (cx, cy) 为中心、radius_m 为半径的区域是否无致命障碍."""
        res = self.map_info.resolution
        mx, my = self.world_to_map(cx, cy)
        if mx is None:
            return False
        # 若使用的是 /global_costmap/costmap，c >= 99 已包含完整内切圆 (25.5cm) 膨胀，
        # 不再额外多扩 1 格，避免在 80cm 窄通道内打点偏心 5cm 时误拦截
        if self.is_inflated_costmap:
            c = self.get_cost(mx, my)
            return 0 <= c < 99

        cell_r = int(math.ceil(radius_m / res))
        for dx in range(-cell_r, cell_r + 1):
            for dy in range(-cell_r, cell_r + 1):
                if dx * dx + dy * dy <= cell_r * cell_r:
                    c = self.get_cost(mx + dx, my + dy)
                    if c >= 98:  # 接近致命障碍
                        return False
        return True

    def _get_footprint_samples(self, res):
        """生成矩形车身 (边+内部稀疏点) 的局部采样坐标缓存, 防止遗漏单格桌腿/柱子."""
        step = max(0.02, res * 0.75)
        key = (round(step, 4), round(self.half_length, 4), round(self.half_width, 4))
        if self._fp_sample_cache is not None and self._fp_sample_cache[0] == key:
            return self._fp_sample_cache[1]

        nx = max(2, int(math.ceil(2.0 * self.half_length / step)))
        ny = max(2, int(math.ceil(2.0 * self.half_width / step)))
        xs = [-self.half_length + (2.0 * self.half_length * i / nx) for i in range(nx + 1)]
        ys = [-self.half_width + (2.0 * self.half_width * j / ny) for j in range(ny + 1)]
        pts = [(lx, ly) for lx in xs for ly in ys]
        self._fp_sample_cache = (key, pts)
        return pts

    def evaluate_footprint_pose(self, cx, cy, yaw):
        """检查矩形车身放置在 (cx, cy, yaw) 时是否与真实致命障碍碰撞, 返回 (is_free, avg_cost)."""
        res = self.map_info.resolution
        pts = self._get_footprint_samples(res)
        cyaw = math.cos(yaw)
        syaw = math.sin(yaw)
        lethal_thresh = 100 if self.is_inflated_costmap else 65

        cost_sum = 0.0
        for lx, ly in pts:
            wx = cx + lx * cyaw - ly * syaw
            wy = cy + lx * syaw + ly * cyaw
            mx, my = self.world_to_map(wx, wy)
            if mx is None:
                return False, 255.0
            c = self.get_cost(mx, my)
            if c >= lethal_thresh:
                return False, float(c)
            if c > 0:
                cost_sum += float(c)
        return True, cost_sum / max(1, len(pts))

    def find_best_footprint_yaw(self, cx, cy, preferred_yaw):
        """校验目标朝向是否会令矩形车身扫墙; 若会碰撞, 在 72 个离散角 (5°步进) 中自动对齐最优安全朝向."""
        if not self.check_footprint_orientation:
            return preferred_yaw, False

        ok, _ = self.evaluate_footprint_pose(cx, cy, preferred_yaw)
        if ok:
            return preferred_yaw, False

        num_bins = 72
        yaws = [-math.pi + (2.0 * math.pi * i / num_bins) for i in range(num_bins)]
        feasible = [False] * num_bins
        avg_costs = [255.0] * num_bins
        for i, cand_yaw in enumerate(yaws):
            cand_ok, avg_cost = self.evaluate_footprint_pose(cx, cy, cand_yaw)
            feasible[i] = cand_ok
            avg_costs[i] = avg_cost

        best_yaw = None
        best_score = float('inf')
        max_margin_steps = 6  # ±30° 角度安全裕量封顶, 窄道内自动居中到最宽可行区间中线
        for i in range(num_bins):
            if not feasible[i]:
                continue
            left_clear = 0
            while left_clear < max_margin_steps and feasible[(i - left_clear - 1) % num_bins]:
                left_clear += 1
            right_clear = 0
            while right_clear < max_margin_steps and feasible[(i + right_clear + 1) % num_bins]:
                right_clear += 1
            ang_margin = min(left_clear, right_clear)
            score = -20.0 * ang_margin + avg_costs[i] + 5.0 * abs(angle_diff(yaws[i], preferred_yaw))
            if score < best_score:
                best_score = score
                best_yaw = yaws[i]
        return best_yaw, (best_yaw is not None)

    def _is_candidate_safe(self, test_x, test_y, preferred_yaw):
        mx, my = self.world_to_map(test_x, test_y)
        if mx is None or my is None:
            return False, None
        c = self.get_cost(mx, my)
        if not (0 <= c < self.cost_thresh and self.is_circle_free(test_x, test_y, self.robot_radius)):
            return False, None
        if self.check_footprint_orientation:
            best_yaw, _ = self.find_best_footprint_yaw(test_x, test_y, preferred_yaw)
            if best_yaw is None:
                return False, None
            return True, best_yaw
        return True, preferred_yaw

    def find_safe_goal(self, orig_x, orig_y, orig_yaw=0.0):
        """在原目标周围寻找最近的可达安全点 (含矩形姿态校验)."""
        robot_pos = self.get_robot_pose()
        res = self.map_info.resolution

        # 0. 近距微调优先：若目标仅轻微点偏在窄道墙边 (<=0.55m)，优先横移吸附到最近的通道中线，不把点拖出窄道
        r_near = res
        while r_near <= min(0.55, self.max_radius):
            num_samples = max(8, int(2.0 * math.pi * r_near / res))
            for i in range(num_samples):
                ang = 2.0 * math.pi * i / num_samples
                test_x = orig_x + r_near * math.cos(ang)
                test_y = orig_y + r_near * math.sin(ang)
                ok, safe_yaw = self._is_candidate_safe(test_x, test_y, orig_yaw)
                if ok:
                    return test_x, test_y, safe_yaw
            r_near += res

        # 1. 中远距策略：沿原目标指向小车位置的射线回退搜索
        if robot_pos is not None:
            rx, ry = robot_pos
            dir_x = rx - orig_x
            dir_y = ry - orig_y
            dist_to_robot = math.hypot(dir_x, dir_y)
            if dist_to_robot > 0.1:
                norm_x = dir_x / dist_to_robot
                norm_y = dir_y / dist_to_robot
                step = res
                cur_dist = 0.2
                while cur_dist <= min(self.max_radius, dist_to_robot):
                    test_x = orig_x + norm_x * cur_dist
                    test_y = orig_y + norm_y * cur_dist
                    pref_yaw = math.atan2(orig_y - test_y, orig_x - test_x)
                    ok, safe_yaw = self._is_candidate_safe(test_x, test_y, pref_yaw)
                    if ok:
                        return test_x, test_y, safe_yaw
                    cur_dist += step

        # 2. 备用策略：同心圆向外波前搜索最近合法点
        step_r = res * 2.0
        r = 0.2
        while r <= self.max_radius:
            num_samples = max(8, int(2.0 * math.pi * r / (res * 2.0)))
            for i in range(num_samples):
                ang = 2.0 * math.pi * i / num_samples
                test_x = orig_x + r * math.cos(ang)
                test_y = orig_y + r * math.sin(ang)
                pref_yaw = math.atan2(orig_y - test_y, orig_x - test_x)
                ok, safe_yaw = self._is_candidate_safe(test_x, test_y, pref_yaw)
                if ok:
                    return test_x, test_y, safe_yaw
            r += step_r

        return None, None, None

    def goal_cb(self, msg: PoseStamped):
        x = msg.pose.position.x
        y = msg.pose.position.y
        orig_yaw = yaw_from_quaternion(msg.pose.orientation)
        self.get_logger().info(f'收到打点目标: ({x:.2f}, {y:.2f}, yaw={math.degrees(orig_yaw):.1f}°)')

        if self.map_info is None:
            self.get_logger().warn('尚未接收到代价地图，原样放行目标点。')
            return

        mx, my = self.world_to_map(x, y)
        if mx is None or my is None:
            if self.allow_unknown_goals:
                self.get_logger().info(f'目标点 ({x:.2f}, {y:.2f}) 位于当前地图范围外(未知区)，放行探索。')
                return
            is_dangerous = True
            cost = 255
        else:
            cost = self.get_cost(mx, my)
            if cost < 0 and self.allow_unknown_goals:
                self.get_logger().info(f'目标点 ({x:.2f}, {y:.2f}) 位于未知区域 (cost=-1)，放行至未知区探索分支。')
                return
            is_dangerous = (cost >= self.cost_thresh) or (not self.is_circle_free(x, y, self.robot_radius))

        if not is_dangerous:
            if self.check_footprint_orientation:
                aligned_yaw, yaw_adjusted = self.find_best_footprint_yaw(x, y, orig_yaw)
                if aligned_yaw is None:
                    # 中心虽然未撞，但窄道内任意朝向矩形都放不下，退回位置投影
                    is_dangerous = True
                elif yaw_adjusted:
                    self.get_logger().warn(
                        f'【目标朝向自动对齐】({x:.2f}, {y:.2f}) 原朝向 {math.degrees(orig_yaw):.1f}° 会令矩形车身擦墙，'
                        f'已自动对齐至走廊方向 {math.degrees(aligned_yaw):.1f}°！')
                    self._dispatch_safe_goal(msg, x, y, x, y, aligned_yaw)
                    return
                else:
                    self.get_logger().info(f'目标点 ({x:.2f}, {y:.2f}) 位置与朝向均安全 (cost: {cost})，正常放行。')
                    return
            else:
                self.get_logger().info(f'目标点 ({x:.2f}, {y:.2f}) 处于安全通畅区域 (cost: {cost})，正常放行。')
                return

        self.get_logger().warn(
            f'【目标安全守护】检测到目标点 ({x:.2f}, {y:.2f}) 位于障碍物内或碰撞危险区 (cost: {cost})！正在计算安全投影点...')

        safe_x, safe_y, safe_yaw = self.find_safe_goal(x, y, orig_yaw)

        if safe_x is None:
            self.get_logger().error(f'未能在此目标周围 {self.max_radius}m 内找到安全通行点！')
            return

        if safe_yaw is None:
            safe_yaw = math.atan2(y - safe_y, x - safe_x)

        self._dispatch_safe_goal(msg, x, y, safe_x, safe_y, safe_yaw)

    def _dispatch_safe_goal(self, orig_msg: PoseStamped, orig_x, orig_y, safe_x, safe_y, safe_yaw):
        q = quaternion_from_yaw(safe_yaw)

        safe_msg = PoseStamped()
        safe_msg.header = orig_msg.header
        safe_msg.pose.position.x = safe_x
        safe_msg.pose.position.y = safe_y
        safe_msg.pose.position.z = 0.0
        safe_msg.pose.orientation.x = q['x']
        safe_msg.pose.orientation.y = q['y']
        safe_msg.pose.orientation.z = q['z']
        safe_msg.pose.orientation.w = q['w']

        dist = math.hypot(safe_x - orig_x, safe_y - orig_y)
        self.get_logger().info(
            f'【目标已成功修正】原始点 ({orig_x:.2f}, {orig_y:.2f}) -> 安全点 ({safe_x:.2f}, {safe_y:.2f}, '
            f'yaw={math.degrees(safe_yaw):.1f}°)，平移距离: {dist:.2f}m')

        # 1. 发布修正后目标话题
        self.safe_goal_pub.publish(safe_msg)

        # 2. 发布 RViz 标记可视化修正过程
        self.publish_markers(orig_x, orig_y, safe_x, safe_y, safe_msg.header)

        # 3. 发送 Action 抢占导航，使机器人前往安全目标
        if self.nav_action_client.wait_for_server(timeout_sec=2.0):
            goal = NavigateToPose.Goal()
            goal.pose = safe_msg
            self.nav_action_client.send_goal_async(goal)
            self.get_logger().info('已将修正后的安全目标派发至 Nav2 NavigateToPose！')

    def publish_markers(self, ox, oy, sx, sy, header):
        marker_array = MarkerArray()

        # 标记 1: 原始障碍物点 (红色球体)
        m_orig = Marker()
        m_orig.header = header
        m_orig.ns = 'original_goal_in_obstacle'
        m_orig.id = 0
        m_orig.type = Marker.SPHERE
        m_orig.action = Marker.ADD
        m_orig.pose.position.x = ox
        m_orig.pose.position.y = oy
        m_orig.pose.position.z = 0.2
        m_orig.scale.x = 0.25
        m_orig.scale.y = 0.25
        m_orig.scale.z = 0.25
        m_orig.color.r = 1.0
        m_orig.color.g = 0.1
        m_orig.color.b = 0.1
        m_orig.color.a = 0.9

        # 标记 2: 安全吸附点 (绿色圆柱)
        m_safe = Marker()
        m_safe.header = header
        m_safe.ns = 'safe_projected_goal'
        m_safe.id = 1
        m_safe.type = Marker.CYLINDER
        m_safe.action = Marker.ADD
        m_safe.pose.position.x = sx
        m_safe.pose.position.y = sy
        m_safe.pose.position.z = 0.15
        m_safe.scale.x = 0.35
        m_safe.scale.y = 0.35
        m_safe.scale.z = 0.3
        m_safe.color.r = 0.1
        m_safe.color.g = 0.9
        m_safe.color.b = 0.2
        m_safe.color.a = 0.9

        # 标记 3: 连线 (黄色箭头 line)
        m_line = Marker()
        m_line.header = header
        m_line.ns = 'projection_line'
        m_line.id = 2
        m_line.type = Marker.LINE_STRIP
        m_line.action = Marker.ADD
        m_line.scale.x = 0.05
        m_line.color.r = 1.0
        m_line.color.g = 0.9
        m_line.color.b = 0.0
        m_line.color.a = 0.8
        p1 = Point(x=ox, y=oy, z=0.2)
        p2 = Point(x=sx, y=sy, z=0.15)
        m_line.points = [p1, p2]

        marker_array.markers = [m_orig, m_safe, m_line]
        self.marker_pub.publish(marker_array)


def main():
    rclpy.init()
    node = GoalSafeProjector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
