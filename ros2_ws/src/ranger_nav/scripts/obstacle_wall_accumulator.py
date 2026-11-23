#!/usr/bin/env python3
"""3D 障碍物立体厚墙挤出节点 (方案2: 2.5D Elevation Extrusion from OccupancyGrid).

核心优势:
1. 基于 SLAM/高精地图已确认的栅格地图 (/map), 走过的地方永久保存, 绝不丢失;
2. 未探索区域为未知状态 (-1), 绝不提前冒出假墙;
3. 彻底避免雷达单帧抖动与车身自遮挡引起的放射状假射线;
4. 墙体具有立体厚度 (Boxes 方块体素积木), 沿高度 Z 轴从最底部的科技蓝平滑渐变到顶部的魅影紫;
5. 算法极轻量, 每次地图更新时毫秒级向量化生成, 占用极低 CPU / GPU。
"""

import os
import struct
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSDurabilityPolicy,
    QoSReliabilityPolicy,
    QoSHistoryPolicy
)
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
import sensor_msgs_py.point_cloud2 as pc2


def pack_rgb_to_float(r, g, b):
    """将 (r, g, b) 打包为 ROS PointCloud2 标准 float32 格式 (0x00RRGGBB)."""
    rgb_int = (int(r) << 16) | (int(g) << 8) | int(b)
    return struct.unpack('f', struct.pack('I', rgb_int))[0]


def get_blue_to_purple_gradient_float(z, z_min=0.05, z_max=1.80):
    """
    高度渐变色映射:
    z_min (最底部): 纯净科技湛蓝 -> (25, 75, 245)
    中间过渡: 蓝紫 -> 靛青紫 -> 紫罗兰
    z_max (最顶部): 高贵优雅魅影紫 -> (180, 25, 220)
    """
    t = float(np.clip((z - z_min) / max(z_max - z_min, 1e-4), 0.0, 1.0))
    r = int(25 + t * (180 - 25))
    g = int(75 + t * (25 - 75))
    b = int(245 + t * (220 - 245))
    return pack_rgb_to_float(r, g, b)


class ObstacleWallAccumulator(Node):
    def __init__(self):
        super().__init__('obstacle_wall_accumulator')

        # 参数配置
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('mode', 'mapping')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('wall_topic', '/obstacles_wall_cloud')
        self.declare_parameter('min_z', 0.05)               # 墙底起始高度 (米)
        self.declare_parameter('max_z', 1.80)               # 墙顶终止高度 (米)
        self.declare_parameter('voxel_step', 0.10)          # 垂直高度分层步长 (米)
        self.declare_parameter('pcd_init_path', '')         # 可选的已有 PCD 预加载路径

        self.map_frame = self.get_parameter('map_frame').value
        self.mode = str(self.get_parameter('mode').value).lower()
        self.map_topic = self.get_parameter('map_topic').value
        self.wall_topic = self.get_parameter('wall_topic').value
        self.min_z = float(self.get_parameter('min_z').value)
        self.max_z = float(self.get_parameter('max_z').value)
        self.voxel_step = float(self.get_parameter('voxel_step').value)
        pcd_path = self.get_parameter('pcd_init_path').value

        # 预计算高度层级与各层对应的蓝紫渐变色 (纯 NumPy 向量化数组, 毫秒级生成大规模地图墙体)
        self.z_levels = np.arange(self.min_z, self.max_z + 0.001, self.voxel_step, dtype=np.float32)
        self.z_rgb_floats = np.array(
            [get_blue_to_purple_gradient_float(z, self.min_z, self.max_z) for z in self.z_levels],
            dtype=np.float32,
        )
        self.last_map_process_time = 0.0
        self.min_map_process_interval = 1.5

        # PointCloud2 字段定义: x, y, z, rgb
        self.pc_fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
        ]

        # 缓存当前构建好的点云消息
        self.cached_cloud_msg = None

        # 1. 发布 3D 渐变立体厚墙点云
        self.pub_wall = self.create_publisher(PointCloud2, self.wall_topic, 1)

        # 2. 严格区分模式:
        # 在 mapping 探索建图模式下, 必须绝对从零开始, 严禁预加载任何先验地图!
        # 在 nav 纯导航模式下, 允许预载入已有 PCD 作为立体底模
        if self.mode != 'mapping' and pcd_path and os.path.isfile(pcd_path):
            self.preload_pcd(pcd_path)
        else:
            self.get_logger().info("建图探索模式 (mapping): 随着 2D SLAM 地图实时探索, 增量构建并永久保留立体厚墙!")

        # 3. 订阅 /map (nav_msgs/OccupancyGrid)
        map_sub_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE
        )
        self.sub_map = self.create_subscription(
            OccupancyGrid,
            self.map_topic,
            self.map_callback,
            map_sub_qos
        )

        # 4. 定时器: 1Hz 持续广播最新立体墙点云 (供新打开的 RViz 或网络订阅端接收)
        self.timer = self.create_timer(1.0, self.timer_publish_callback)

        self.get_logger().info(
            f"ObstacleWallAccumulator (方案2: 2.5D 高度挤出与蓝紫渐变) 已就绪! "
            f"高度 [{self.min_z:.2f}m ~ {self.max_z:.2f}m], 发布至 {self.wall_topic}"
        )

    def preload_pcd(self, pcd_path):
        """nav 导航模式下从已有 PCD 提取墙体并生成渐变色."""
        try:
            with open(pcd_path, 'rb') as f:
                data_type = b'binary'
                while True:
                    line = f.readline()
                    if line.startswith(b'DATA'):
                        parts = line.split()
                        if len(parts) >= 2:
                            data_type = parts[1].lower()
                        break

                if data_type == b'binary':
                    raw = f.read()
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

            # 过滤高度
            h_mask = (pts[:, 2] >= self.min_z) & (pts[:, 2] <= self.max_z)
            wall_pts = pts[h_mask]

            # 体素降采样 (0.10m)
            vox = np.floor(wall_pts / 0.10).astype(np.int32)
            _, idx = np.unique(vox, axis=0, return_index=True)
            sampled = wall_pts[idx]

            points = []
            for p in sampled:
                rgb_f = get_blue_to_purple_gradient_float(p[2], self.min_z, self.max_z)
                points.append([p[0], p[1], p[2], rgb_f])

            header = Header()
            header.stamp = self.get_clock().now().to_msg()
            header.frame_id = self.map_frame
            self.cached_cloud_msg = pc2.create_cloud(header, self.pc_fields, points)
            self.pub_wall.publish(self.cached_cloud_msg)
            self.get_logger().info(f"成功从 PCD 预载入 {len(points)} 个蓝紫渐变墙体点!")
        except Exception as e:
            self.get_logger().warn(f"预载入 PCD 失败: {e}")

    def map_callback(self, msg: OccupancyGrid):
        """接收最新占用栅格地图, 进行纯 NumPy 向量化 2.5D 高度挤出与蓝紫渐变渲染."""
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if self.cached_cloud_msg is not None and (now_s - self.last_map_process_time) < self.min_map_process_interval:
            return

        w, h = msg.info.width, msg.info.height
        if w <= 0 or h <= 0:
            return

        grid = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
        res = float(msg.info.resolution)
        origin_x = float(msg.info.origin.position.x)
        origin_y = float(msg.info.origin.position.y)

        # 提取已确认的障碍物栅格 (grid >= 65, 杜绝未探索未知 -1 与自由走廊 0)
        occ_y, occ_x = np.where(grid >= 65)
        num_cells = int(occ_x.size)
        if num_cells == 0:
            return

        # 大规模建筑地图 (>8000 墙体栅格) 自动步进抽稀, 避免百万级点云挤占 RViz 与 DDS 带宽
        if num_cells > 8000:
            stride = int(np.ceil(num_cells / 8000.0))
            occ_x = occ_x[::stride]
            occ_y = occ_y[::stride]
            num_cells = int(occ_x.size)

        wx = (origin_x + (occ_x.astype(np.float32) + 0.5) * res)
        wy = (origin_y + (occ_y.astype(np.float32) + 0.5) * res)
        num_z = int(self.z_levels.size)
        total_pts = num_cells * num_z

        cloud_arr = np.empty((total_pts, 4), dtype=np.float32)
        cloud_arr[:, 0] = np.repeat(wx, num_z)
        cloud_arr[:, 1] = np.repeat(wy, num_z)
        cloud_arr[:, 2] = np.tile(self.z_levels, num_cells)
        cloud_arr[:, 3] = np.tile(self.z_rgb_floats, num_cells)

        out = PointCloud2()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.map_frame
        out.height = 1
        out.width = total_pts
        out.fields = self.pc_fields
        out.is_bigendian = False
        out.point_step = 16
        out.row_step = total_pts * 16
        out.is_dense = True
        out.data = cloud_arr.tobytes()

        self.last_map_process_time = now_s
        self.cached_cloud_msg = out
        self.pub_wall.publish(out)

    def timer_publish_callback(self):
        """低频定时刷新最新墙体点云."""
        if self.cached_cloud_msg is not None:
            self.cached_cloud_msg.header.stamp = self.get_clock().now().to_msg()
            self.pub_wall.publish(self.cached_cloud_msg)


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
