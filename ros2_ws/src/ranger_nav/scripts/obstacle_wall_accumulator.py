#!/usr/bin/env python3
"""3D 障碍物实体厚墙累积节点 (Obstacle Wall Accumulator).

功能:
1. 订阅激光地面分割后的真实障碍物点云 (/segmentation/obstacle);
2. 通过 TF 实时变换至 map 全局坐标系;
3. 进行高度过滤与空间 3D 体素化网格 (Voxel Grid) 聚合, 自动去重并剔除噪声;
4. 随着自主探索建图与导航, 将激光扫描打到的所有障碍物完整持久化保留并实时更新;
5. 持续发布全局 3D 障碍物厚墙点云 (/obstacles_wall_cloud), 配合 RViz 的 Boxes 立体方块渲染,
   呈现出如同真实砖墙/建筑实体一样的厚实紫色墙壁效果 (汇报级学术视觉 UI).
"""

import os
import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs


def quaternion_to_matrix(q, t):
    """将四元数 (x, y, z, w) 和平移 (x, y, z) 转换为 4x4 变换矩阵."""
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


class ObstacleWallAccumulator(Node):
    def __init__(self):
        super().__init__('obstacle_wall_accumulator')

        # 参数配置
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('mode', 'mapping')
        self.declare_parameter('obstacle_topic', '/segmentation/obstacle')
        self.declare_parameter('wall_topic', '/obstacles_wall_cloud')
        self.declare_parameter('voxel_size', 0.10)          # 体素方块尺寸 (米)
        self.declare_parameter('min_z', 0.10)               # 最低高度过滤 (剔除残余地面)
        self.declare_parameter('max_z', 1.80)               # 最高高度过滤 (天花板过滤)
        self.declare_parameter('pcd_init_path', '')         # 可选的已有 PCD 预加载路径

        self.map_frame = self.get_parameter('map_frame').value
        self.mode = str(self.get_parameter('mode').value).lower()
        self.obstacle_topic = self.get_parameter('obstacle_topic').value
        self.wall_topic = self.get_parameter('wall_topic').value
        self.voxel_size = float(self.get_parameter('voxel_size').value)
        self.min_z = float(self.get_parameter('min_z').value)
        self.max_z = float(self.get_parameter('max_z').value)
        pcd_path = self.get_parameter('pcd_init_path').value

        # TF 监听器
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 障碍物体素空间集合: key 为 (vx, vy, vz) 整数元组, 保持唯一与常数级内存
        self.voxel_set = set()
        self.wall_points = []

        # 严格区分模式:
        # 在 mapping (无图建图探索) 模式下, 必须绝对从零开始, 严禁预加载任何先验地图!
        # 只有在非 mapping (如 nav 导航模式) 下, 才允许载入已有地图作为底图
        if self.mode != 'mapping' and pcd_path and os.path.isfile(pcd_path):
            self.preload_pcd(pcd_path)
        else:
            self.get_logger().info("建图探索模式 (mapping): 初始状态完全空白, 随着雷达实时探测从无到有构建厚墙!")

        # 订阅障碍物点云
        self.sub_obstacle = self.create_subscription(
            PointCloud2,
            self.obstacle_topic,
            self.obstacle_callback,
            10
        )

        # 发布累积的 3D 厚墙点云
        self.pub_wall = self.create_publisher(PointCloud2, self.wall_topic, 1)

        # 5Hz 定时器发布最新的累积墙体 (低频高效)
        self.timer = self.create_timer(0.2, self.publish_wall_cloud)

        self.get_logger().info(
            f"ObstacleWallAccumulator 已启动: 订阅 {self.obstacle_topic}, "
            f"体素分辨率 {self.voxel_size:.2f}m, 发布至 {self.wall_topic}"
        )

    def preload_pcd(self, pcd_path):
        """预先载入已有 3D PCD 地图并提取厚墙体素 (支持二进制与 ASCII PCD)."""
        try:
            with open(pcd_path, 'rb') as f:
                header = []
                data_type = b'binary'
                while True:
                    line = f.readline()
                    header.append(line)
                    if line.startswith(b'DATA'):
                        parts = line.split()
                        if len(parts) >= 2:
                            data_type = parts[1].lower()
                        break

                if data_type == b'binary':
                    raw = f.read()
                    # 每个点 8 个 float32 (x, y, z, intensity, normal_x, normal_y, normal_z, curvature)
                    arr = np.frombuffer(raw, dtype=np.float32).reshape(-1, 8)
                    pts = arr[:, :3]
                else:
                    pts_list = []
                    for line in f:
                        parts = line.strip().split()
                        if len(parts) >= 3:
                            try:
                                pts_list.append([float(parts[0]), float(parts[1]), float(parts[2])])
                            except ValueError:
                                pass
                    pts = np.array(pts_list, dtype=np.float32)

            h_mask = (pts[:, 2] >= self.min_z) & (pts[:, 2] <= self.max_z)
            wall_pts = pts[h_mask]
            self.add_points(wall_pts)
            self.get_logger().info(f"成功从 PCD 预载入 {len(self.voxel_set)} 个墙体体素!")
        except Exception as e:
            self.get_logger().warn(f"预载入 PCD 失败: {e}")

    def obstacle_callback(self, msg: PointCloud2):
        """处理最新一帧雷达障碍物点云."""
        try:
            # 查找从 msg.header.frame_id 到 map 的位姿变换
            tf = self.tf_buffer.lookup_transform(
                self.map_frame,
                msg.header.frame_id,
                rclpy.time.Time()
            )
        except Exception:
            return

        # 快速提取 (N, 3) numpy 数组
        raw_pts = pc2.read_points_numpy(msg, field_names=('x', 'y', 'z'))
        if raw_pts.size == 0:
            return

        # 滤除 NaN 与 Inf
        valid_mask = np.isfinite(raw_pts).all(axis=1)
        pts = raw_pts[valid_mask]
        if pts.shape[0] == 0:
            return

        # 计算 4x4 变换矩阵
        mat = quaternion_to_matrix(tf.transform.rotation, tf.transform.translation)

        # 矩阵变换到 map 全局坐标系
        pts_map = np.dot(pts, mat[:3, :3].T) + mat[:3, 3]

        # 高度阈值过滤 (确保不误录残存地面与上方天花板)
        h_mask = (pts_map[:, 2] >= self.min_z) & (pts_map[:, 2] <= self.max_z)
        valid_pts = pts_map[h_mask]
        if valid_pts.shape[0] == 0:
            return

        self.add_points(valid_pts)

    def add_points(self, pts: np.ndarray):
        """将点集合并至全局体素集合, 实现持久化厚墙累积."""
        inv_v = 1.0 / self.voxel_size
        coords = np.floor(pts * inv_v).astype(np.int32)
        unique_coords = np.unique(coords, axis=0)

        for c in unique_coords:
            key = (int(c[0]), int(c[1]), int(c[2]))
            if key not in self.voxel_set:
                self.voxel_set.add(key)
                center_pt = (
                    (c[0] + 0.5) * self.voxel_size,
                    (c[1] + 0.5) * self.voxel_size,
                    (c[2] + 0.5) * self.voxel_size,
                )
                self.wall_points.append(center_pt)

    def publish_wall_cloud(self):
        """定时发布全局累积的 3D 实体厚墙点云."""
        if not self.wall_points:
            return

        # 构建 PointCloud2 消息
        pts_arr = np.array(self.wall_points, dtype=np.float32)
        header = PointCloud2().header
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.map_frame

        cloud_msg = pc2.create_cloud_xyz32(header, pts_arr)
        self.pub_wall.publish(cloud_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleWallAccumulator()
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
