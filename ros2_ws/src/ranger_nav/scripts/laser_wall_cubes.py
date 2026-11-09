#!/usr/bin/env python3
"""激光雷达射线阻挡感知与 3D 实体方格厚墙生成节点 (Laser Wall Cubes).

原理与实现方案:
1. 直接读取激光雷达实时扫描射线 (/scan);
2. 计算每条激光射线打在障碍物上的阻挡落点 (r >= min_range 且 r <= max_range);
3. 通过 TF 树 (lookup_transform) 将阻挡点实时变换至全局 map 坐标系;
4. 离散化为空间网格单元 (Grid Resolution: 0.08m), 记录阻挡方格坐标;
5. 建图探索模式 (mapping) 下初始状态 100% 空白，未探测区域绝对不出现任何方格;
6. 随着小车开荒推进，雷达射线打到的障碍物处实时长出 3D 立体方格 (Marker.CUBE_LIST)，
   并完整持久化保留，呈现出深紫色、有厚度、有高度的实体墙壁效果 (汇报级学术视觉 UI).
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from tf2_ros import Buffer, TransformListener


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


class LaserWallCubes(Node):
    def __init__(self):
        super().__init__('laser_wall_cubes')

        # 参数配置
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('marker_topic', '/wall_marker_array')
        self.declare_parameter('wall_cloud_topic', '/obstacles_wall_cloud')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('mode', 'mapping')
        self.declare_parameter('wall_height', 0.60)           # 墙体垂直高度 (米)
        self.declare_parameter('grid_resolution', 0.08)       # 实体方格边长 (米)
        self.declare_parameter('wall_thickness_scale', 1.15)  # 方格微幅膨胀消除拼缝
        self.declare_parameter('max_detection_range', 6.5)    # 雷达探测与成墙最大有效距离 (米)

        self.scan_topic = self.get_parameter('scan_topic').value
        self.marker_topic = self.get_parameter('marker_topic').value
        self.wall_cloud_topic = self.get_parameter('wall_cloud_topic').value
        self.map_frame = self.get_parameter('map_frame').value
        self.mode = str(self.get_parameter('mode').value).lower()
        self.wall_height = float(self.get_parameter('wall_height').value)
        self.res = float(self.get_parameter('grid_resolution').value)
        self.thickness_scale = float(self.get_parameter('wall_thickness_scale').value)
        self.max_range = float(self.get_parameter('max_detection_range').value)

        # TF 监听器
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 已阻挡的墙体方格集合 (gx, gy) 整数坐标, 保证唯一性并零重复内存
        self.blocked_cells = set()
        self.dirty = False

        # 发布器: 3D MarkerArray (用于 RViz 硬件加速立体墙) 与 PointCloud2 (双向兼容)
        self.pub_marker = self.create_publisher(MarkerArray, self.marker_topic, 1)
        self.pub_cloud = self.create_publisher(PointCloud2, self.wall_cloud_topic, 1)

        # 订阅激光雷达射线 (使用 SensorDataQoS 兼容各种发布者)
        self.sub_scan = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            qos_profile_sensor_data
        )

        # 仅在已有地图导航模式 (mode == 'nav') 下预载入静态地图的阻挡区域
        if self.mode == 'nav':
            map_qos = QoSProfile(
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
            )
            self.sub_map = self.create_subscription(
                OccupancyGrid,
                '/map',
                self.map_callback,
                map_qos
            )
            self.get_logger().info("导航模式 (nav): 监听静态地图以预载入已知墙壁.")
        else:
            self.get_logger().info("建图探索模式 (mapping): 初始 100% 空白，严格依据雷达射线阻挡实时筑墙！")

        # 5 Hz 周期刷新发布器 (低频高效, 极度平滑)
        self.timer = self.create_timer(0.2, self.publish_timer_callback)

    def scan_callback(self, msg: LaserScan):
        """核心射线阻挡检测: 直接读取雷达射线, 计算阻挡坐标并生成方格."""
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame,
                msg.header.frame_id,
                rclpy.time.Time()
            )
        except Exception:
            return

        ranges = np.array(msg.ranges, dtype=np.float32)
        n_rays = len(ranges)
        if n_rays == 0:
            return

        # 判定阻挡条件:
        # 1. 距离值有限 (finite, 非 inf 且非 nan);
        # 2. 距离大于最小有效测距;
        # 3. 距离小于激光量程且小于最大成墙探测距离 (过滤超出探索视界的远端假点)
        cutoff_max = min(msg.range_max - 0.05, self.max_range)
        valid_mask = np.isfinite(ranges) & (ranges >= msg.range_min + 0.05) & (ranges <= cutoff_max)
        if not np.any(valid_mask):
            return

        valid_idx = np.where(valid_mask)[0]
        angles = msg.angle_min + valid_idx * msg.angle_increment
        r = ranges[valid_mask]

        # 计算阻挡点在激光雷达坐标系下的相对坐标
        xl = r * np.cos(angles)
        yl = r * np.sin(angles)
        zl = np.zeros_like(xl)
        pts_local = np.stack([xl, yl, zl], axis=1)

        # 坐标变换至 map 全局参考系
        mat = quaternion_to_matrix(tf.transform.rotation, tf.transform.translation)
        pts_map = np.dot(pts_local, mat[:3, :3].T) + mat[:3, 3]

        # 栅格量化归一化
        inv_res = 1.0 / self.res
        gx = np.floor(pts_map[:, 0] * inv_res + 0.5).astype(np.int32)
        gy = np.floor(pts_map[:, 1] * inv_res + 0.5).astype(np.int32)

        new_added = False
        for i in range(len(gx)):
            cell = (int(gx[i]), int(gy[i]))
            if cell not in self.blocked_cells:
                self.blocked_cells.add(cell)
                self.dirty = True
                new_added = True

        if new_added:
            self.get_logger().info(
                f"激光射线阻挡感知: 实时新增墙体方格, 当前累计 {len(self.blocked_cells)} 块方格墙",
                throttle_duration_sec=2.0
            )

    def map_callback(self, msg: OccupancyGrid):
        """导航模式下载入已有地图的障碍物栅格."""
        if self.mode != 'nav':
            return

        res = msg.info.resolution
        origin_x = msg.info.origin.position.x
        origin_y = msg.info.origin.position.y
        w = msg.info.width
        h = msg.info.height
        if w <= 0 or h <= 0:
            return

        grid = np.array(msg.data, dtype=np.int8).reshape((h, w))
        occupied_y, occupied_x = np.where(grid > 50)

        inv_res = 1.0 / self.res
        px = origin_x + (occupied_x.astype(np.float32) + 0.5) * res
        py = origin_y + (occupied_y.astype(np.float32) + 0.5) * res

        gx = np.floor(px * inv_res + 0.5).astype(np.int32)
        gy = np.floor(py * inv_res + 0.5).astype(np.int32)

        for i in range(len(gx)):
            self.blocked_cells.add((int(gx[i]), int(gy[i])))

        self.dirty = True
        self.get_logger().info(f"导航底图载入完毕: 初始化 {len(self.blocked_cells)} 个已知实体墙方格.")

    def publish_timer_callback(self):
        """周期性发布立体厚墙 MarkerArray 与 PointCloud2."""
        if not self.blocked_cells:
            return

        # 若数据发生更新或初次发布, 构建最新消息
        res = self.res
        center_z = self.wall_height / 2.0
        now_msg = self.get_clock().now().to_msg()

        # 1. 发布 3D 立体方格厚墙 (CUBE_LIST Marker)
        marker_array = MarkerArray()
        marker = Marker()
        marker.header.frame_id = self.map_frame
        marker.header.stamp = now_msg
        marker.ns = "obstacle_wall_cubes"
        marker.id = 0
        marker.type = Marker.CUBE_LIST
        marker.action = Marker.ADD

        # 尺寸: 横向按分辨率微幅外扩形成无缝墙体, 垂直拔地而起 0.60m
        marker.scale.x = res * self.thickness_scale
        marker.scale.y = res * self.thickness_scale
        marker.scale.z = self.wall_height

        # 优雅深紫色 (RGB: 157, 77, 215 / #9d4dd7)
        marker.color.r = 0.61
        marker.color.g = 0.30
        marker.color.b = 0.84
        marker.color.a = 1.0

        pts = []
        cloud_pts = []
        for gx, gy in self.blocked_cells:
            x = float(gx * res)
            y = float(gy * res)
            p = Point()
            p.x = x
            p.y = y
            p.z = center_z
            pts.append(p)
            cloud_pts.append([x, y, center_z])

        marker.points = pts
        marker_array.markers.append(marker)
        self.pub_marker.publish(marker_array)

        # 2. 同步发布 PointCloud2 (以防用户在 RViz 中开启点云 Boxes 显示)
        header = PointCloud2().header
        header.stamp = now_msg
        header.frame_id = self.map_frame
        cloud_arr = np.array(cloud_pts, dtype=np.float32)
        cloud_msg = pc2.create_cloud_xyz32(header, cloud_arr)
        self.pub_cloud.publish(cloud_msg)

        self.dirty = False


def main(args=None):
    rclpy.init(args=args)
    node = LaserWallCubes()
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
