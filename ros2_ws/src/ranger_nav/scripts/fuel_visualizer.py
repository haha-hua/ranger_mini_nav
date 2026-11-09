#!/usr/bin/env python3
"""HKUST FUEL (Fast UAV Exploration) 风格全套科研探索可视化系统 (ROS 2).

完全对标 HKUST-Aerial-Robotics/FUEL 的 RViz 顶刊汇报级视觉效果:
1. 经典暖白羊皮纸学术底色 (Background: #FFFDE0 / 255, 253, 224);
2. 全局环境半透明幽灵剪影 (/map_generator/global_cloud, Alpha 0.025, 灰色底模);
3. 实时探索实体深灰体素立体墙 (/real_map, Boxes 3D 体素积木, 优雅深炭黑 35, 38, 46);
4. 增量前沿信息结构 (/planning_vis/frontier, FUEL 经典多色彩虹点云方块簇 drawCubes);
5. 激光雷达传感器视场角锥 (/planning_vis/sensor_fov, 动态金黄线框锥体);
6. 历史执行真实轨迹线 (/planning/travel_traj, 深海蓝航迹线);
7. 实时规划探索全局路径 (/planning_vis/trajectory, 荧光翠绿规划线).
"""

import os
import math
import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    qos_profile_sensor_data,
    QoSProfile,
    QoSDurabilityPolicy,
    QoSReliabilityPolicy,
    QoSHistoryPolicy
)
from sensor_msgs.msg import LaserScan, PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
from nav_msgs.msg import OccupancyGrid, Path
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from tf2_ros import Buffer, TransformListener


def get_fuel_color(h, alpha=0.85):
    """FUEL 原版 getColor 算法: 彩虹色轮插值映射 [0, 1] -> RGBA."""
    h1 = float(h) % 1.0
    if h1 < 1.0 / 6.0:
        l = (h1 - 0.0) * 6.0
        return (1.0, 0.0, l, alpha)  # Red to Magenta
    elif h1 < 2.0 / 6.0:
        l = (h1 - 1.0 / 6.0) * 6.0
        return (1.0 - l, 0.0, 1.0, alpha)  # Magenta to Blue
    elif h1 < 3.0 / 6.0:
        l = (h1 - 2.0 / 6.0) * 6.0
        return (0.0, l, 1.0, alpha)  # Blue to Cyan
    elif h1 < 4.0 / 6.0:
        l = (h1 - 3.0 / 6.0) * 6.0
        return (0.0, 1.0, 1.0 - l, alpha)  # Cyan to Green
    elif h1 < 5.0 / 6.0:
        l = (h1 - 4.0 / 6.0) * 6.0
        return (l, 1.0, 0.0, alpha)  # Green to Yellow
    else:
        l = (h1 - 5.0 / 6.0) * 6.0
        return (1.0, 1.0 - l, 0.0, alpha)  # Yellow to Red


def quaternion_to_matrix(q, t):
    """四元数与位移转 4x4 变换矩阵."""
    x, y, z, w = q.x, q.y, q.z, q.w
    tx, ty, tz = t.x, t.y, t.z

    r00 = 1.0 - 2.0 * (y * y + z * z)
    r01 = 2.0 * (x * y - z * w)
    r02 = 2.0 * (x * z + y * w)

    r10 = 2.0 * (x * y + z * w)
    r11 = 1.0 - 2.0 * (x * x + z * z)
    r12 = 2.0 * (y * z - x * w)

    r20 = 2.0 * (x * z - y * w)
    r21 = 2.0 * (y * z + x * w)
    r22 = 1.0 - 2.0 * (x * x + y * y)

    return np.array([
        [r00, r01, r02, tx],
        [r10, r11, r12, ty],
        [r20, r21, r22, tz],
        [0.0, 0.0, 0.0, 1.0]
    ], dtype=np.float32)


class FuelVisualizer(Node):
    def __init__(self):
        super().__init__('fuel_visualizer')

        # 参数配置
        self.declare_parameter('pcd_path', '')
        self.declare_parameter('mode', 'mapping')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('lidar_frame', 'livox_frame')
        self.declare_parameter('wall_height', 0.55)           # 实体墙高度 (米)
        self.declare_parameter('voxel_size', 0.08)            # 体素方格尺寸 (米)

        self.pcd_path = self.get_parameter('pcd_path').value
        self.mode = str(self.get_parameter('mode').value).lower()
        self.map_frame = self.get_parameter('map_frame').value
        self.robot_frame = self.get_parameter('robot_frame').value
        self.lidar_frame = self.get_parameter('lidar_frame').value
        self.wall_height = float(self.get_parameter('wall_height').value)
        self.voxel_size = float(self.get_parameter('voxel_size').value)

        # TF 监听器
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 1. 幽灵底模发布器 (simulation_map, 仅发布一次, Transient Local)
        transient_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )
        self.pub_ghost_map = self.create_publisher(PointCloud2, '/map_generator/global_cloud', transient_qos)
        if self.pcd_path and os.path.isfile(self.pcd_path):
            self.publish_ghost_map(self.pcd_path)

        # 2. 真实探索体素墙发布器 (/real_map, PointCloud2 with Boxes style)
        self.pub_real_map = self.create_publisher(PointCloud2, '/real_map', 1)

        # 3. 前沿信息结构 (FIS) 彩虹方块发布器 (/planning_vis/frontier, MarkerArray)
        self.pub_frontier = self.create_publisher(MarkerArray, '/planning_vis/frontier', 10)
        self.last_frontier_num = 0

        # 4. 传感器视场角锥发布器 (/planning_vis/sensor_fov, Marker)
        self.pub_sensor_fov = self.create_publisher(Marker, '/planning_vis/sensor_fov', 1)

        # 5. 真实航行轨迹发布器 (/planning/travel_traj, Marker)
        self.pub_travel_traj = self.create_publisher(Marker, '/planning/travel_traj', 1)
        self.travel_points = []
        self.last_pose = None

        # 6. 规划全局路径发布器 (/planning_vis/trajectory, Marker)
        self.pub_planned_traj = self.create_publisher(Marker, '/planning_vis/trajectory', 1)

        # 订阅建图 OccupancyGrid (/map)
        map_sub_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )
        self.sub_map = self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_sub_qos)

        # 订阅 Nav2 规划路径 (/plan)
        self.sub_plan = self.create_subscription(Path, '/plan', self.plan_callback, 10)

        # 定时器: 10 Hz 更新机器人航行轨迹与传感器视场角锥
        self.timer_robot = self.create_timer(0.1, self.update_robot_state_callback)

        # 定时器: 2 Hz 定期刷新已探索实体墙点云 (低频高效)
        self.timer_map = self.create_timer(0.5, self.publish_real_map_callback)

        # 内部状态缓存
        self.occupied_voxels = set()  # (vx, vy, vz)
        self.real_map_dirty = False
        self.map_info = None
        self.grid_data = None

        self.get_logger().info("HKUST FUEL 风格科研可视化系统已就绪！")

    def publish_ghost_map(self, pcd_path):
        """载入全局点云并降采样为幽灵环境底模 (/map_generator/global_cloud)."""
        try:
            with open(pcd_path, 'rb') as f:
                while True:
                    line = f.readline()
                    if line.startswith(b'DATA'):
                        break
                raw = f.read()

            arr = np.frombuffer(raw, dtype=np.float32).reshape(-1, 8)
            pts = arr[:, :3]
            valid = np.isfinite(pts).all(axis=1)
            pts = pts[valid]

            # 0.16m 体素降采样, 精简轻量
            vox = np.floor(pts / 0.16).astype(np.int32)
            _, idx = np.unique(vox, axis=0, return_index=True)
            ghost_pts = pts[idx]

            header = PointCloud2().header
            header.stamp = self.get_clock().now().to_msg()
            header.frame_id = self.map_frame
            msg = pc2.create_cloud_xyz32(header, ghost_pts)
            self.pub_ghost_map.publish(msg)
            self.get_logger().info(f"幽灵底模加载完成: 发布 {len(ghost_pts)} 个微透明环境背景点")
        except Exception as e:
            self.get_logger().warn(f"加载幽灵底模失败: {e}")

    def map_callback(self, msg: OccupancyGrid):
        """处理最新占用栅格地图: 提取探索墙体并计算前沿彩虹簇 (FIS)."""
        w, h = msg.info.width, msg.info.height
        if w <= 0 or h <= 0:
            return

        self.map_info = msg.info
        self.grid_data = np.array(msg.data, dtype=np.int8).reshape((h, w))

        # 1. 提取探索打到的实体墙障碍物 (grid > 50)
        occ_y, occ_x = np.where(self.grid_data > 50)
        res = msg.info.resolution
        origin_x = msg.info.origin.position.x
        origin_y = msg.info.origin.position.y

        # 将每个障碍物栅格在垂直方向堆叠立体体素 (0.05m ~ 0.55m, 步长 0.10m)
        z_levels = np.arange(0.08, self.wall_height + 0.01, 0.10, dtype=np.float32)
        inv_vox = 1.0 / self.voxel_size

        for i in range(len(occ_x)):
            wx = origin_x + (occ_x[i] + 0.5) * res
            wy = origin_y + (occ_y[i] + 0.5) * res
            vx = int(np.floor(wx * inv_vox + 0.5))
            vy = int(np.floor(wy * inv_vox + 0.5))
            for z in z_levels:
                vz = int(np.floor(z * inv_vox + 0.5))
                k = (vx, vy, vz)
                if k not in self.occupied_voxels:
                    self.occupied_voxels.add(k)
                    self.real_map_dirty = True

        # 2. 提取并聚类前沿信息结构 (FIS: Frontier Information Structure)
        self.extract_and_publish_frontiers(self.grid_data, msg.info)

    def extract_and_publish_frontiers(self, grid, info):
        """FUEL 前沿提取与聚类算法: 提取未知边界并着色发布彩虹方块簇 (drawCubes)."""
        # 前沿定义: 自由网格 (grid == 0) 且与未知网格 (grid == -1) 8-相邻
        unknown_u8 = (grid == -1).astype(np.uint8)
        kernel = np.ones((3, 3), np.uint8)
        dilated_unknown = cv2.dilate(unknown_u8, kernel, iterations=1)
        frontier_mask = (grid == 0) & (dilated_unknown > 0)

        # 连通域空间聚类
        num_labels, labels = cv2.connectedComponents(frontier_mask.astype(np.uint8))
        res = info.resolution
        origin_x = info.origin.position.x
        origin_y = info.origin.position.y

        marker_array = MarkerArray()
        valid_cluster_idx = 0
        total_valid = 0

        # 第一遍统计有效聚类数量 (过滤小于 3 点的噪声碎片)
        valid_clusters = []
        for l in range(1, num_labels):
            pts_y, pts_x = np.where(labels == l)
            if len(pts_x) >= 3:
                valid_clusters.append((pts_x, pts_y))
        total_valid = len(valid_clusters)

        now_msg = self.get_clock().now().to_msg()

        # 为每个前沿簇分配 FUEL 彩虹色，并构建 CUBE_LIST
        for i, (pts_x, pts_y) in enumerate(valid_clusters):
            marker = Marker()
            marker.header.frame_id = self.map_frame
            marker.header.stamp = now_msg
            marker.ns = "fuel_frontiers"
            marker.id = i
            marker.type = Marker.CUBE_LIST
            marker.action = Marker.ADD

            marker.scale.x = self.voxel_size * 1.1
            marker.scale.y = self.voxel_size * 1.1
            marker.scale.z = 0.12  # 前沿方块高度

            # FUEL 原版彩虹色
            r, g, b, a = get_fuel_color(float(i) / max(total_valid, 1), alpha=0.90)
            marker.color.r = r
            marker.color.g = g
            marker.color.b = b
            marker.color.a = a

            marker.points = []
            for j in range(len(pts_x)):
                p = Point()
                p.x = float(origin_x + (pts_x[j] + 0.5) * res)
                p.y = float(origin_y + (pts_y[j] + 0.5) * res)
                p.z = 0.15  # 略微浮空，极其醒目
                marker.points.append(p)

            marker_array.markers.append(marker)

        # 清除已探索消失的多余旧簇
        for i in range(total_valid, self.last_frontier_num):
            del_marker = Marker()
            del_marker.header.frame_id = self.map_frame
            del_marker.header.stamp = now_msg
            del_marker.ns = "fuel_frontiers"
            del_marker.id = i
            del_marker.action = Marker.DELETE
            marker_array.markers.append(del_marker)

        self.last_frontier_num = total_valid
        self.pub_frontier.publish(marker_array)

    def publish_real_map_callback(self):
        """定期发布累积的探索实体立体墙 (/real_map)."""
        if not self.occupied_voxels or not self.real_map_dirty:
            return

        res = self.voxel_size
        pts = np.array([[k[0] * res, k[1] * res, k[2] * res] for k in self.occupied_voxels], dtype=np.float32)

        header = PointCloud2().header
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.map_frame
        cloud_msg = pc2.create_cloud_xyz32(header, pts)
        self.pub_real_map.publish(cloud_msg)
        self.real_map_dirty = False

    def update_robot_state_callback(self):
        """10Hz 更新机器人历史执行航迹与传感器视场角锥 (FoV)."""
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.robot_frame,
                rclpy.time.Time()
            )
        except Exception:
            return

        pos = tf.transform.translation
        cur_x, cur_y, cur_z = pos.x, pos.y, pos.z

        # 1. 累积真实航线
        if self.last_pose is None:
            self.travel_points.append(Point(x=cur_x, y=cur_y, z=0.08))
            self.last_pose = (cur_x, cur_y)
        else:
            dx = cur_x - self.last_pose[0]
            dy = cur_y - self.last_pose[1]
            if math.hypot(dx, dy) >= 0.05:  # 每移动 5cm 记录一个航迹点
                self.travel_points.append(Point(x=cur_x, y=cur_y, z=0.08))
                self.last_pose = (cur_x, cur_y)

        # 发布历史航迹线 (深海蓝 #1e3a8a)
        traj_marker = Marker()
        traj_marker.header.frame_id = self.map_frame
        traj_marker.header.stamp = self.get_clock().now().to_msg()
        traj_marker.ns = "fuel_travel_traj"
        traj_marker.id = 0
        traj_marker.type = Marker.LINE_STRIP
        traj_marker.action = Marker.ADD
        traj_marker.scale.x = 0.038  # 线宽
        traj_marker.color.r = 0.12
        traj_marker.color.g = 0.23
        traj_marker.color.b = 0.54
        traj_marker.color.a = 1.0
        traj_marker.points = self.travel_points
        self.pub_travel_traj.publish(traj_marker)

        # 2. 发布传感器视场角锥 (FoV Frustum Wireframe in lidar_frame)
        fov_marker = Marker()
        fov_marker.header.frame_id = self.lidar_frame
        fov_marker.header.stamp = self.get_clock().now().to_msg()
        fov_marker.ns = "fuel_sensor_fov"
        fov_marker.id = 0
        fov_marker.type = Marker.LINE_LIST
        fov_marker.action = Marker.ADD
        fov_marker.scale.x = 0.022  # 线宽

        # FUEL 经典亮金黄 (#f59e0b)
        fov_marker.color.r = 0.96
        fov_marker.color.g = 0.62
        fov_marker.color.b = 0.04
        fov_marker.color.a = 0.85

        # 构建长 2.2m、水平 ±32°、垂直 ±16° 的角锥视场线框
        L = 2.2
        w = L * math.tan(math.radians(32.0))
        h = L * math.tan(math.radians(16.0))

        origin = Point(x=0.0, y=0.0, z=0.0)
        c0 = Point(x=L, y=w, z=h)
        c1 = Point(x=L, y=-w, z=h)
        c2 = Point(x=L, y=-w, z=-h)
        c3 = Point(x=L, y=w, z=-h)

        # 4条射线 + 4条底框边缘线
        fov_marker.points = [
            origin, c0,
            origin, c1,
            origin, c2,
            origin, c3,
            c0, c1,
            c1, c2,
            c2, c3,
            c3, c0
        ]
        self.pub_sensor_fov.publish(fov_marker)

    def plan_callback(self, msg: Path):
        """将全局规划路径转为 FUEL 翠绿平滑规划线 (/planning_vis/trajectory)."""
        if not msg.poses:
            return

        marker = Marker()
        marker.header.frame_id = msg.header.frame_id if msg.header.frame_id else self.map_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "fuel_planned_traj"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.055  # 规划线宽

        # FUEL 经典荧光翠绿 (#10b981)
        marker.color.r = 0.06
        marker.color.g = 0.72
        marker.color.b = 0.51
        marker.color.a = 0.95

        marker.points = [Point(x=p.pose.position.x, y=p.pose.position.y, z=0.12) for p in msg.poses]
        self.pub_planned_traj.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = FuelVisualizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
