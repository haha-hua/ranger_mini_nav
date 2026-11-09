#!/usr/bin/env python3
"""HKUST FUEL (Fast UAV Exploration) 风格全套科研探索可视化系统 (ROS 2).

完全对标 HKUST-Aerial-Robotics/FUEL 的 RViz 顶刊汇报级视觉效果:
1. 经典暖白羊皮纸学术底色 (Background: #FFFDE0 / 255, 253, 224);
2. 全局环境半透明幽灵剪影 (/map_generator/global_cloud, Alpha 0.025, 灰色底模);
3. 真实探索实体立体墙 (/real_map, Boxes 3D 体素积木, 随高度 Z 紫红-洋红-金黄渐变色彩, 告别纯黑死色);
4. 动态自由空间修剪与连通滤波 (杜绝雷达射线与近场遮挡导致的放射状障碍物格子);
5. 彻底关闭单向相机视场锥体 (FoV Cone), 适配全向 360° 激光雷达;
6. 增量前沿信息结构 (/planning_vis/frontier, FUEL 经典多色彩虹点云方块簇 drawCubes);
7. 真实航行轨迹线 (/planning/travel_traj, 深海蓝航迹线);
8. 规划探索全局路径 (/planning_vis/trajectory, 荧光翠绿规划线);
9. 已探索安全自由空间底模 (/fuel_vis/explored_free_space, 半透明天蓝色平整地面).
"""

import os
import math
import struct
import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSDurabilityPolicy,
    QoSReliabilityPolicy,
    QoSHistoryPolicy
)
from sensor_msgs.msg import PointCloud2, PointField
import sensor_msgs_py.point_cloud2 as pc2
from nav_msgs.msg import OccupancyGrid, Path
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener


def get_fuel_frontier_color(h, alpha=0.90):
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


def pack_rgb_to_float(r, g, b):
    """将 (r, g, b) 打包为 ROS PointCloud2 标准 float32 格式 (0x00RRGGBB)."""
    rgb_int = (int(r) << 16) | (int(g) << 8) | int(b)
    return struct.unpack('f', struct.pack('I', rgb_int))[0]


def get_wall_height_color_float(z, z_min=0.08, z_max=0.60):
    """
    根据高度 Z 映射为经典的科研顶刊学术紫红洋红暖金渐变色 (告别死黑色):
    z_min (底部): 深靛蓝紫 (Deep Violet / Indigo) -> (75, 20, 180)
    z_mid1 (中低部): 鲜艳紫红 (Vivid Purple) -> (170, 25, 160)
    z_mid2 (中高部): 艳丽洋红粉 (Vivid Magenta Pink) -> (235, 40, 120)
    z_max (顶部): 暖金橙黄 (Warm Gold Amber) -> (255, 175, 20)
    """
    t = float(np.clip((z - z_min) / max(z_max - z_min, 1e-4), 0.0, 1.0))
    if t < 0.33:
        s = t / 0.33
        r = int(75 + s * (170 - 75))
        g = int(20 + s * (25 - 20))
        b = int(180 - s * (180 - 160))
    elif t < 0.66:
        s = (t - 0.33) / 0.33
        r = int(170 + s * (235 - 170))
        g = int(25 + s * (40 - 25))
        b = int(160 - s * (160 - 120))
    else:
        s = (t - 0.66) / 0.34
        r = int(235 + s * (255 - 235))
        g = int(40 + s * (175 - 40))
        b = int(120 - s * (120 - 20))
    return pack_rgb_to_float(r, g, b)


class FuelVisualizer(Node):
    def __init__(self):
        super().__init__('fuel_visualizer')

        # 参数配置
        self.declare_parameter('pcd_path', '')
        self.declare_parameter('mode', 'mapping')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('wall_height', 0.60)           # 实体墙高度 (米)
        self.declare_parameter('voxel_size', 0.08)            # 体素方格尺寸 (米)

        self.pcd_path = self.get_parameter('pcd_path').value
        self.mode = str(self.get_parameter('mode').value).lower()
        self.map_frame = self.get_parameter('map_frame').value
        self.robot_frame = self.get_parameter('robot_frame').value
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

        # 2. 真实探索体素墙发布器 (/real_map, PointCloud2 with RGB & Boxes style)
        self.pub_real_map = self.create_publisher(PointCloud2, '/real_map', 1)

        # 3. 前沿信息结构 (FIS) 彩虹方块发布器 (/planning_vis/frontier, MarkerArray)
        self.pub_frontier = self.create_publisher(MarkerArray, '/planning_vis/frontier', 10)
        self.last_frontier_num = 0

        # 4. 真实航行轨迹发布器 (/planning/travel_traj, Marker)
        self.pub_travel_traj = self.create_publisher(Marker, '/planning/travel_traj', 1)
        self.travel_points = []
        self.last_pose = None

        # 5. 规划全局路径发布器 (/planning_vis/trajectory, Marker)
        self.pub_planned_traj = self.create_publisher(Marker, '/planning_vis/trajectory', 1)

        # 6. 已探索自由空间底模发布器 (/fuel_vis/explored_free_space, Marker)
        self.pub_free_space = self.create_publisher(Marker, '/fuel_vis/explored_free_space', 1)

        # 订阅建图 OccupancyGrid (/map)
        map_sub_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE
        )
        self.sub_map = self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_sub_qos)

        # 订阅 Nav2 规划路径 (/plan)
        self.sub_plan = self.create_subscription(Path, '/plan', self.plan_callback, 10)

        # 定时器: 10 Hz 更新机器人航行轨迹
        self.timer_robot = self.create_timer(0.1, self.update_robot_state_callback)

        # 定时器: 2 Hz 定期刷新已探索实体墙与自由底板
        self.timer_map = self.create_timer(0.5, self.publish_real_map_callback)

        # 内部状态缓存: 2D 占用柱字典 (vx, vy) -> (wx, wy)
        self.occupied_columns = {}
        self.real_map_dirty = False
        self.map_info = None

        # 预计算高度层级与各层 RGB 颜色
        self.z_levels = np.arange(0.08, self.wall_height + 0.01, self.voxel_size, dtype=np.float32)
        self.z_rgb_floats = [get_wall_height_color_float(z, 0.08, self.wall_height) for z in self.z_levels]

        # PointCloud2 字段定义: x, y, z, rgb
        self.pc_fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
        ]

        self.get_logger().info("HKUST FUEL 顶刊科研探索可视化系统已就绪（全向雷达自适应/立体高度渐变/零假射线噪声）！")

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
        """处理最新占用栅格地图: 动态修剪自由空间、提取连通墙面、计算前沿彩虹簇 (FIS)."""
        w, h = msg.info.width, msg.info.height
        if w <= 0 or h <= 0:
            return

        self.map_info = msg.info
        grid = np.array(msg.data, dtype=np.int8).reshape((h, w))
        res = msg.info.resolution
        origin_x = msg.info.origin.position.x
        origin_y = msg.info.origin.position.y
        inv_vox = 1.0 / self.voxel_size

        # -------------------------------------------------------------
        # 1. 动态自由空间修剪 (Free Space Pruning):
        # 彻底解决“打出去的射线全都是障碍物格子”的核心方案：
        # 当 SLAM 射线穿过并确认某区域为自由空间 (grid == 0) 时，
        # 立即从已占用柱字典中剔除任何曾经被误判的旧栅格！
        # -------------------------------------------------------------
        free_y, free_x = np.where(grid == 0)
        for i in range(len(free_x)):
            wx = origin_x + (free_x[i] + 0.5) * res
            wy = origin_y + (free_y[i] + 0.5) * res
            vx = int(np.floor(wx * inv_vox + 0.5))
            vy = int(np.floor(wy * inv_vox + 0.5))
            if (vx, vy) in self.occupied_columns:
                del self.occupied_columns[(vx, vy)]
                self.real_map_dirty = True

        # -------------------------------------------------------------
        # 2. 高置信度障碍物提取与连通域去噪 (Denoised Wall Extraction):
        # 只保留占用概率 >= 65 的高置信度格子，杜绝边缘跳变噪声；
        # 同时进行连通域面积滤波 (area >= 2)，滤除孤立的单像素射线噪点。
        # -------------------------------------------------------------
        occ_mask = (grid >= 65).astype(np.uint8)
        num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(occ_mask, connectivity=8)

        filtered_occ_mask = np.zeros_like(occ_mask)
        for label_id in range(1, num_labels):
            area = stats[label_id, cv2.CC_STAT_AREA]
            if area >= 2:  # 实体墙壁必然具有连通面积，杜绝孤立放射线噪点
                filtered_occ_mask[labels == label_id] = 1

        occ_y, occ_x = np.where(filtered_occ_mask > 0)
        for i in range(len(occ_x)):
            wx = origin_x + (occ_x[i] + 0.5) * res
            wy = origin_y + (occ_y[i] + 0.5) * res
            vx = int(np.floor(wx * inv_vox + 0.5))
            vy = int(np.floor(wy * inv_vox + 0.5))
            if (vx, vy) not in self.occupied_columns:
                self.occupied_columns[(vx, vy)] = (wx, wy)
                self.real_map_dirty = True

        # -------------------------------------------------------------
        # 3. 提取并聚类前沿信息结构 (FIS: Frontier Information Structure)
        # -------------------------------------------------------------
        self.extract_and_publish_frontiers(grid, msg.info)

        # -------------------------------------------------------------
        # 4. 发布半透明天蓝色已探索自由空间底模
        # -------------------------------------------------------------
        self.publish_free_space_plane(grid, msg.info)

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

        valid_clusters = []
        for l in range(1, num_labels):
            pts_y, pts_x = np.where(labels == l)
            if len(pts_x) >= 3:
                valid_clusters.append((pts_x, pts_y))
        total_valid = len(valid_clusters)

        now_msg = self.get_clock().now().to_msg()
        marker_array = MarkerArray()

        # 为每个前沿簇分配 FUEL 彩虹色，并构建 CUBE_LIST
        for i, (pts_x, pts_y) in enumerate(valid_clusters):
            marker = Marker()
            marker.header.frame_id = self.map_frame
            marker.header.stamp = now_msg
            marker.ns = "fuel_frontiers"
            marker.id = i
            marker.type = Marker.CUBE_LIST
            marker.action = Marker.ADD

            marker.scale.x = self.voxel_size * 1.15
            marker.scale.y = self.voxel_size * 1.15
            marker.scale.z = 0.12  # 前沿方块高度

            # FUEL 原版彩虹色
            r, g, b, a = get_fuel_frontier_color(float(i) / max(total_valid, 1), alpha=0.92)
            marker.color.r = r
            marker.color.g = g
            marker.color.b = b
            marker.color.a = a

            marker.points = []
            for j in range(len(pts_x)):
                p = Point()
                p.x = float(origin_x + (pts_x[j] + 0.5) * res)
                p.y = float(origin_y + (pts_y[j] + 0.5) * res)
                p.z = 0.14  # 醒目浮空展示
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

    def publish_free_space_plane(self, grid, info):
        """发布学术探索经典半透明天蓝色平整地面底模 (/fuel_vis/explored_free_space)."""
        free_y, free_x = np.where(grid == 0)
        if len(free_x) == 0:
            return

        # 抽样显示 (每步间隔 2 个栅格, 极大降低 RViz 渲染负荷)
        step = 2
        sel_x = free_x[::step]
        sel_y = free_y[::step]

        res = info.resolution
        origin_x = info.origin.position.x
        origin_y = info.origin.position.y

        marker = Marker()
        marker.header.frame_id = self.map_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "fuel_free_plane"
        marker.id = 0
        marker.type = Marker.CUBE_LIST
        marker.action = Marker.ADD

        # 方块扁平覆盖地面
        marker.scale.x = res * step * 1.05
        marker.scale.y = res * step * 1.05
        marker.scale.z = 0.015

        # FUEL 学术经典清爽天蓝色 (#38bdf8), 半透明 0.35
        marker.color.r = 0.22
        marker.color.g = 0.74
        marker.color.b = 0.97
        marker.color.a = 0.35

        marker.points = []
        for i in range(len(sel_x)):
            p = Point()
            p.x = float(origin_x + (sel_x[i] + 0.5) * res)
            p.y = float(origin_y + (sel_y[i] + 0.5) * res)
            p.z = 0.01  # 紧贴地面平整展示
            marker.points.append(p)

        self.pub_free_space.publish(marker)

    def publish_real_map_callback(self):
        """定期发布随高度 Z 轴紫红-洋红-暖橙渐变的探索立体墙 (/real_map)."""
        if not self.real_map_dirty:
            return

        points = []
        for (wx, wy) in self.occupied_columns.values():
            for z, rgb_float in zip(self.z_levels, self.z_rgb_floats):
                points.append([wx, wy, z, rgb_float])

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.map_frame

        cloud_msg = pc2.create_cloud(header, self.pc_fields, points)
        self.pub_real_map.publish(cloud_msg)
        self.real_map_dirty = False

    def update_robot_state_callback(self):
        """10Hz 更新机器人历史执行真实航迹线 (/planning/travel_traj)."""
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.robot_frame,
                rclpy.time.Time()
            )
        except Exception:
            return

        pos = tf.transform.translation
        cur_x, cur_y = pos.x, pos.y

        # 累积真实航线 (每位移 >= 5cm 记录一个航迹点)
        if self.last_pose is None:
            self.travel_points.append(Point(x=cur_x, y=cur_y, z=0.08))
            self.last_pose = (cur_x, cur_y)
        else:
            dx = cur_x - self.last_pose[0]
            dy = cur_y - self.last_pose[1]
            if math.hypot(dx, dy) >= 0.05:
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
