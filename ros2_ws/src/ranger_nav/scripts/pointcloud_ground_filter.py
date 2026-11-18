#!/usr/bin/env python3
"""Filter ground points out of FAST-LIO registered 3D point clouds.

Subscribes to /cloud_registered (voxel-downsampled in lidar_odom), estimates
the local horizontal ground plane around the sensor via Z-histogram peak
detection + SVD plane refinement, and publishes non-ground points above the
estimated ground plane to /cloud_registered_no_ground.
"""

from typing import Optional, Tuple

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
import tf2_ros


def _find_xyz_offsets(fields) -> Optional[Tuple[int, int, int]]:
    """Return byte offsets for FLOAT32 x, y, z fields, or None if missing."""
    offsets = {}
    for field in fields:
        if field.name in ('x', 'y', 'z') and field.datatype == PointField.FLOAT32:
            offsets[field.name] = field.offset
    if len(offsets) < 3:
        return None
    return offsets['x'], offsets['y'], offsets['z']


def _extract_finite_xyz_and_bytes(
    msg: PointCloud2,
    offsets: Tuple[int, int, int],
) -> Tuple[np.ndarray, np.ndarray]:
    """Return finite (N, 3) float32 coordinates and raw (N, point_step) bytes."""
    total_pts = int(msg.width) * int(msg.height)
    step = int(msg.point_step)
    if total_pts <= 0 or step <= 0:
        return np.empty((0, 3), dtype=np.float32), np.empty((0, step), dtype=np.uint8)

    raw_bytes = np.frombuffer(msg.data, dtype=np.uint8)
    expected_len = total_pts * step
    if raw_bytes.size < expected_len:
        return np.empty((0, 3), dtype=np.float32), np.empty((0, step), dtype=np.uint8)

    endian = '>' if msg.is_bigendian else '<'
    f32 = f'{endian}f4'
    xyz_dtype = np.dtype({
        'names': ['x', 'y', 'z'],
        'formats': [f32, f32, f32],
        'offsets': list(offsets),
        'itemsize': step,
    })
    structured = np.frombuffer(raw_bytes, dtype=xyz_dtype, count=total_pts)
    xyz = np.column_stack((structured['x'], structured['y'], structured['z'])).astype(
        np.float32, copy=False
    )
    row_bytes = raw_bytes[:expected_len].reshape(total_pts, step)

    finite_mask = np.all(np.isfinite(xyz), axis=1)
    return xyz[finite_mask], row_bytes[finite_mask]


def _find_lowest_dense_z(z_vals: np.ndarray, bin_size: float, min_points: int) -> float:
    """Locate the lowest significant horizontal Z peak (prefers floor over plateaus)."""
    z_min = float(np.min(z_vals))
    z_max = float(np.max(z_vals))
    if z_max - z_min <= bin_size:
        return float(np.median(z_vals))

    edges = np.arange(z_min, z_max + bin_size, bin_size, dtype=np.float32)
    if edges.size < 2:
        return float(np.median(z_vals))

    hist, _ = np.histogram(z_vals, bins=edges)
    max_count = int(np.max(hist))
    if max_count <= 0:
        return float(np.median(z_vals))

    # Pick the lowest bin with significant support so elevated flat surfaces
    # (e.g., box tops) cannot override the floor below them.
    sig_thresh = max(min_points // 3, int(0.25 * max_count), 1)
    sig_indices = np.flatnonzero(hist >= sig_thresh)
    idx = int(sig_indices[0]) if sig_indices.size > 0 else int(np.argmax(hist))
    return 0.5 * float(edges[idx] + edges[idx + 1])


def _fit_plane_svd(
    points: np.ndarray, min_normal_z: float
) -> Optional[Tuple[np.ndarray, float]]:
    """Fit plane n.x + d = 0 with upward normal; reject if steeper than min_normal_z."""
    if len(points) < 3:
        return None
    centroid = np.mean(points, axis=0, dtype=np.float64)
    centered = points.astype(np.float64) - centroid
    _, _, vt = np.linalg.svd(centered, full_matrices=False)
    normal = vt[-1]
    if normal[2] < 0.0:
        normal = -normal
    if normal[2] < min_normal_z:
        return None
    d = -float(np.dot(normal, centroid))
    return normal.astype(np.float32), float(d)


class PointCloudGroundFilter(Node):
    """Adaptive ground-plane filter for registered 3D LiDAR point clouds."""

    def __init__(self) -> None:
        super().__init__('pointcloud_ground_filter')

        self.declare_parameter('input_topic', '/cloud_registered')
        self.declare_parameter('output_topic', '/cloud_registered_no_ground')
        self.declare_parameter('sensor_frame', 'livox_frame')
        self.declare_parameter('min_height_above_ground', 0.20)
        self.declare_parameter('max_height_above_ground', 6.0)
        self.declare_parameter('default_sensor_height', 0.49)
        self.declare_parameter('ground_search_radius', 10.0)
        self.declare_parameter('min_below_sensor', 0.25)
        self.declare_parameter('bin_size', 0.04)
        self.declare_parameter('plane_band', 0.06)
        self.declare_parameter('min_ground_points', 40)
        self.declare_parameter('min_normal_z', 0.96)

        input_topic = str(self.get_parameter('input_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)
        self.sensor_frame = str(self.get_parameter('sensor_frame').value)
        self.min_height = float(self.get_parameter('min_height_above_ground').value)
        self.max_height = float(self.get_parameter('max_height_above_ground').value)
        self.default_sensor_height = float(
            self.get_parameter('default_sensor_height').value
        )
        self.search_radius_sq = float(
            self.get_parameter('ground_search_radius').value
        ) ** 2
        self.min_below_sensor = float(self.get_parameter('min_below_sensor').value)
        self.bin_size = float(self.get_parameter('bin_size').value)
        self.plane_band = float(self.get_parameter('plane_band').value)
        self.min_ground_points = int(self.get_parameter('min_ground_points').value)
        self.min_normal_z = float(self.get_parameter('min_normal_z').value)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.last_sensor_pos = (0.0, 0.0, 0.0)
        self.last_plane: Optional[Tuple[np.ndarray, float]] = None

        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.pub = self.create_publisher(PointCloud2, output_topic, qos)
        self.sub = self.create_subscription(PointCloud2, input_topic, self._cloud_cb, qos)

        self.get_logger().info(
            f'PointCloudGroundFilter ready: {input_topic} -> {output_topic} '
            f'(min_height_above_ground={self.min_height:.2f}m)'
        )

    def _get_sensor_pos(self, cloud_frame: str) -> Tuple[float, float, float]:
        """Query latest sensor translation in the cloud frame without blocking."""
        if not cloud_frame or cloud_frame == self.sensor_frame:
            return (0.0, 0.0, 0.0)
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                cloud_frame,
                self.sensor_frame,
                Time(),
                timeout=Duration(seconds=0.0),
            )
            tr = tf_msg.transform.translation
            self.last_sensor_pos = (float(tr.x), float(tr.y), float(tr.z))
        except tf2_ros.TransformException:
            pass
        return self.last_sensor_pos

    def _resolve_ground_plane(
        self, xyz: np.ndarray, sensor_pos: Tuple[float, float, float]
    ) -> Tuple[np.ndarray, float]:
        """Estimate local ground plane or fall back to cached / default horizontal plane."""
        lx, ly, lz = sensor_pos
        dx = xyz[:, 0] - lx
        dy = xyz[:, 1] - ly
        cand_mask = (
            (dx * dx + dy * dy <= self.search_radius_sq)
            & (xyz[:, 2] < lz - self.min_below_sensor)
            & (xyz[:, 2] > lz - 2.0)
        )
        cand = xyz[cand_mask]

        if len(cand) >= self.min_ground_points:
            peak_z = _find_lowest_dense_z(cand[:, 2], self.bin_size, self.min_ground_points)
            band = cand[np.abs(cand[:, 2] - peak_z) <= self.plane_band]
            if len(band) >= self.min_ground_points:
                fitted = _fit_plane_svd(band, self.min_normal_z)
                if fitted is not None:
                    normal, d = fitted
                    dists = np.abs(cand @ normal + d)
                    refined_inliers = cand[dists <= 0.75 * self.plane_band]
                    if len(refined_inliers) >= self.min_ground_points:
                        refined = _fit_plane_svd(refined_inliers, self.min_normal_z)
                        if refined is not None:
                            fitted = refined
                    self.last_plane = fitted
                    return fitted

        if self.last_plane is not None:
            return self.last_plane

        default_normal = np.array([0.0, 0.0, 1.0], dtype=np.float32)
        default_d = -(lz - self.default_sensor_height)
        return default_normal, float(default_d)

    def _cloud_cb(self, msg: PointCloud2) -> None:
        offsets = _find_xyz_offsets(msg.fields)
        if offsets is None:
            return

        xyz, row_bytes = _extract_finite_xyz_and_bytes(msg, offsets)
        if len(xyz) == 0:
            kept_bytes = row_bytes
        else:
            sensor_pos = self._get_sensor_pos(msg.header.frame_id)
            normal, d = self._resolve_ground_plane(xyz, sensor_pos)
            heights = xyz @ normal + d
            keep_mask = (heights >= self.min_height) & (heights <= self.max_height)
            kept_bytes = row_bytes[keep_mask]

        out = PointCloud2()
        out.header = msg.header
        out.height = 1
        out.width = int(len(kept_bytes))
        out.fields = msg.fields
        out.is_bigendian = msg.is_bigendian
        out.point_step = msg.point_step
        out.row_step = out.width * int(msg.point_step)
        out.is_dense = True
        out.data = kept_bytes.tobytes()
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PointCloudGroundFilter()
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
