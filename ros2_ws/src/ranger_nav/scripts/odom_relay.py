#!/usr/bin/env python3
"""Republish Ignition DiffDrive odometry and lidar in the standard ROS frames.

The Fortress (gz-sim 6) DiffDrive system hard-codes model-scoped frame names
('<model>/odom' -> '<model>/base_link'), and the gpu_lidar publishes scans
with a scoped sensor frame ('<model>/base_link/lidar'). This node does what
the Gazebo Classic diff drive plugin does for ROS 2: republish the Odometry
message with the standard 'odom'/'base_link' frames, broadcast the
odom->base_link TF, and rewrite the LaserScan frame_id to 'laser_link'.
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, PointCloud2, Imu
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped, Twist


class OdomRelay(Node):

    def __init__(self):
        super().__init__('odom_relay')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('odom_in', '/odom_raw')
        self.declare_parameter('odom_out', '/odom')
        self.declare_parameter('wheel_odom_topic', '/wheel_odom')
        self.declare_parameter('lidar_x', 0.21)
        self.declare_parameter('lidar_z', 0.20)
        self.declare_parameter('lidar_z_offset', 0.51)
        self.declare_parameter('publish_tf', False)  # TF is published by FAST-LIO (lidar_odom -> base_link)
        self.declare_parameter('publish_lidar_odom_tf', False)  # Must stay False when FAST-LIO publishes lidar_odom -> base_link
        self.declare_parameter('scan_frame', 'laser_link')
        self.declare_parameter('scan_in', '/scan_raw')
        self.declare_parameter('scan_out', '/scan')
        self.declare_parameter('livox_frame', 'livox_frame')
        self.declare_parameter('pc_in', '/livox/lidar/pointcloud_raw')
        self.declare_parameter('pc_out', '/livox/lidar/pointcloud')
        self.declare_parameter('imu_in', '/livox/imu_raw')
        self.declare_parameter('imu_out', '/livox/imu')
        self.declare_parameter('relay_raw_sensors', True)

        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.lidar_x = float(self.get_parameter('lidar_x').value)
        self.lidar_z = float(self.get_parameter('lidar_z').value)
        self.lidar_z_offset = float(self.get_parameter('lidar_z_offset').value)
        self.publish_tf = self.get_parameter('publish_tf').value
        self.publish_lidar_odom_tf = bool(self.get_parameter('publish_lidar_odom_tf').value)
        self.scan_frame = self.get_parameter('scan_frame').value
        self.livox_frame = self.get_parameter('livox_frame').value
        self.relay_raw_sensors = bool(self.get_parameter('relay_raw_sensors').value)

        self.latest_wheel_odom = None
        self.latest_wheel_odom_time = 0.0
        self.prev_pose_time = None
        self.prev_bx = 0.0
        self.prev_by = 0.0
        self.prev_yaw = 0.0
        self.est_vx = 0.0
        self.est_vy = 0.0
        self.est_wz = 0.0
        self.last_fl_pose = None
        self.last_fl_stamp_s = 0.0
        self.last_fl_wall_s = 0.0
        self.last_reverse_cmd_time = -10.0
        self._scan_trig_cache = None

        self.odom_pub = self.create_publisher(
            Odometry, self.get_parameter('odom_out').value, 30)

        # Relay FAST-LIO /Odometry to /odom for Nav2 consumption
        self.create_subscription(
            Odometry, '/Odometry', self.fastlio_cb, 30)

        if not self.relay_raw_sensors:
            self.tf_pub = self.create_publisher(TFMessage, '/tf', 50)
            self.create_subscription(
                Odometry, self.get_parameter('wheel_odom_topic').value, self.wheel_odom_cb, 30)
            self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_cb, 20)
            self.create_subscription(Twist, '/cmd_vel_nav', self.cmd_vel_cb, 20)

            scan_pub_qos = QoSProfile(
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=10,
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.VOLATILE,
            )
            self.scan_local_pub = self.create_publisher(LaserScan, '/scan_local', scan_pub_qos)
            self.create_subscription(
                LaserScan, self.get_parameter('scan_out').value, self.real_scan_cb, qos_profile_sensor_data)

            # Do NOT publish duplicate lidar_odom -> base_link TF alongside FAST-LIO unless explicitly enabled:
            # dual publishers on the same TF edge at skewed timestamps corrupt slam_toolbox scan-pose lookups.
            if self.publish_lidar_odom_tf:
                self.tf_freshen_timer = self.create_timer(0.02, self.tf_freshen_cb)

        if self.relay_raw_sensors:
            self.tf_pub = self.create_publisher(TFMessage, '/tf', 30)
            self.create_subscription(
                Odometry, self.get_parameter('odom_in').value, self.cb, 30)

            self.scan_pub = self.create_publisher(
                LaserScan, self.get_parameter('scan_out').value, 10)
            self.create_subscription(
                LaserScan, self.get_parameter('scan_in').value, self.scan_cb, 10)

            self.pc_pub = self.create_publisher(
                PointCloud2, self.get_parameter('pc_out').value, 10)
            self.create_subscription(
                PointCloud2, self.get_parameter('pc_in').value, self.pc_cb, 10)

            self.imu_pub = self.create_publisher(
                Imu, self.get_parameter('imu_out').value, 50)
            self.create_subscription(
                Imu, self.get_parameter('imu_in').value, self.imu_cb, 50)

    def wheel_odom_cb(self, msg):
        self.latest_wheel_odom = msg
        self.latest_wheel_odom_time = self.get_clock().now().nanoseconds * 1e-9

    def cmd_vel_cb(self, msg: Twist):
        if msg.linear.x < -0.02:
            self.last_reverse_cmd_time = self.get_clock().now().nanoseconds * 1e-9

    def real_scan_cb(self, msg: LaserScan):
        """Publish /scan_local for local_costmap: clears rear-butt wake during forward motion,
        while preserving 100% of side walls and immediately restoring rear points on BackUp.
        (Speed adaptation lives in the dedicated speed_governor.py node.)"""
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if (now_s - self.last_reverse_cmd_time) < 0.45:
            self.scan_local_pub.publish(msg)
            return

        n = len(msg.ranges)
        if n == 0:
            self.scan_local_pub.publish(msg)
            return

        cache_key = (n, msg.angle_min, msg.angle_increment)
        if self._scan_trig_cache is None or self._scan_trig_cache[0] != cache_key:
            angles = msg.angle_min + np.arange(n, dtype=np.float32) * msg.angle_increment
            self._scan_trig_cache = (cache_key, np.cos(angles), np.sin(angles))
        _, cos_a, sin_a = self._scan_trig_cache

        r = np.asarray(msg.ranges, dtype=np.float32).copy()
        valid = np.isfinite(r) & (r >= msg.range_min) & (r <= 1.55)
        had_rear_wake = False
        if np.any(valid):
            valid_idx = np.flatnonzero(valid)
            xb = r[valid_idx] * cos_a[valid_idx] + self.lidar_x
            yb = r[valid_idx] * sin_a[valid_idx]
            # Direct rear-butt shadow behind rear axle (xb in [-1.30, -0.32], |yb| <= 0.32m):
            # Side walls even in 72cm corridors (|yb| >= 0.36m) and 90cm T-junctions (|yb| >= 0.45m) are untouched.
            rear_wake = (xb < -0.32) & (xb > -1.30) & (np.abs(yb) <= 0.32)
            if np.any(rear_wake):
                r[valid_idx[rear_wake]] = np.inf
                had_rear_wake = True

        if had_rear_wake:
            out = LaserScan()
            out.header = msg.header
            out.angle_min = msg.angle_min
            out.angle_max = msg.angle_max
            out.angle_increment = msg.angle_increment
            out.time_increment = msg.time_increment
            out.scan_time = msg.scan_time
            out.range_min = msg.range_min
            out.range_max = msg.range_max
            out.ranges = r.tolist()
            out.intensities = msg.intensities
            self.scan_local_pub.publish(out)
            return

        self.scan_local_pub.publish(msg)

    def tf_freshen_cb(self):
        """Keep lidar_odom -> base_link fresh at 50 Hz between 10 Hz FAST-LIO scans."""
        if self.last_fl_pose is None:
            return
        now_clock = self.get_clock().now()
        now_s = now_clock.nanoseconds * 1e-9
        if (now_s - self.last_fl_wall_s) > 0.25 or now_s <= (self.last_fl_stamp_s + 0.005):
            return

        dt = min(0.15, max(0.0, now_s - self.last_fl_stamp_s))
        bx, by, tz_lo, qx, qy, qz, qw, yaw = self.last_fl_pose

        if self.latest_wheel_odom is not None and (now_s - self.latest_wheel_odom_time) < 0.25:
            vx = float(self.latest_wheel_odom.twist.twist.linear.x)
            wz = float(self.latest_wheel_odom.twist.twist.angular.z)
        else:
            vx = float(self.est_vx)
            wz = float(self.est_wz)

        mid_yaw = yaw + 0.5 * wz * dt
        pred_x = bx + vx * math.cos(mid_yaw) * dt
        pred_y = by + vx * math.sin(mid_yaw) * dt

        half_dtheta = 0.5 * wz * dt
        sz = math.sin(half_dtheta)
        cz = math.cos(half_dtheta)
        nx = qx * cz + qy * sz
        ny = -qx * sz + qy * cz
        nz = qw * sz + qz * cz
        nw = qw * cz - qz * sz

        stamp_out_s = self.last_fl_stamp_s + dt
        sec = int(stamp_out_s)
        nsec = int((stamp_out_s - sec) * 1_000_000_000)

        t = TransformStamped()
        t.header.stamp.sec = sec
        t.header.stamp.nanosec = nsec
        t.header.frame_id = 'lidar_odom'
        t.child_frame_id = self.base_frame
        t.transform.translation.x = pred_x
        t.transform.translation.y = pred_y
        t.transform.translation.z = tz_lo
        t.transform.rotation.x = nx
        t.transform.rotation.y = ny
        t.transform.rotation.z = nz
        t.transform.rotation.w = nw
        self.tf_pub.publish(TFMessage(transforms=[t]))

    def fastlio_cb(self, msg):
        # Relay FAST-LIO odometry to /odom for Nav2 consumption
        if not self.relay_raw_sensors:
            # Transform pose from livox_frame in lidar_odom -> base_link in odom (matching TF!)
            q = msg.pose.pose.orientation
            qx, qy, qz, qw = q.x, q.y, q.z, q.w
            ox, oy, oz = -self.lidar_x, 0.0, -self.lidar_z
            dx = (1.0 - 2.0 * (qy * qy + qz * qz)) * ox + 2.0 * (qx * qz + qw * qy) * oz
            dy = 2.0 * (qx * qy + qw * qz) * ox + 2.0 * (qy * qz - qw * qx) * oz
            dz = 2.0 * (qx * qz - qw * qy) * ox + (1.0 - 2.0 * (qx * qx + qy * qy)) * oz
            bx = msg.pose.pose.position.x + dx
            by = msg.pose.pose.position.y + dy
            tz_lo = msg.pose.pose.position.z + dz
            bz = tz_lo + self.lidar_z_offset
            msg.pose.pose.position.x = bx
            msg.pose.pose.position.y = by
            msg.pose.pose.position.z = bz

            # Populate real-time robot velocity (FAST-LIO leaves twist == 0!)
            now_s = self.get_clock().now().nanoseconds * 1e-9
            yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
            stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.last_fl_pose = (bx, by, tz_lo, qx, qy, qz, qw, yaw)
            self.last_fl_stamp_s = stamp_s
            self.last_fl_wall_s = now_s
            if self.prev_pose_time is not None:
                dt = stamp_s - self.prev_pose_time
                if 0.01 < dt < 0.5:
                    vx_w = (bx - self.prev_bx) / dt
                    vy_w = (by - self.prev_by) / dt
                    dyaw = math.atan2(math.sin(yaw - self.prev_yaw), math.cos(yaw - self.prev_yaw))
                    vx_b = vx_w * math.cos(yaw) + vy_w * math.sin(yaw)
                    vy_b = -vx_w * math.sin(yaw) + vy_w * math.cos(yaw)
                    wz_b = dyaw / dt
                    self.est_vx = 0.5 * self.est_vx + 0.5 * vx_b
                    self.est_vy = 0.5 * self.est_vy + 0.5 * vy_b
                    self.est_wz = 0.5 * self.est_wz + 0.5 * wz_b
            self.prev_pose_time = stamp_s
            self.prev_bx = bx
            self.prev_by = by
            self.prev_yaw = yaw

            if self.latest_wheel_odom is not None and (now_s - self.latest_wheel_odom_time) < 0.4:
                msg.twist.twist = self.latest_wheel_odom.twist.twist
            else:
                msg.twist.twist.linear.x = self.est_vx
                msg.twist.twist.linear.y = self.est_vy
                msg.twist.twist.angular.z = self.est_wz

        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        self.odom_pub.publish(msg)

    def cb(self, msg):
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        # Only publish raw odom if fast_lio isn't overriding, or when publish_tf is explicitly enabled
        if self.publish_tf:
            self.odom_pub.publish(msg)
            t = TransformStamped()
            t.header = msg.header
            t.child_frame_id = self.base_frame
            t.transform.translation.x = msg.pose.pose.position.x
            t.transform.translation.y = msg.pose.pose.position.y
            t.transform.translation.z = msg.pose.pose.position.z
            t.transform.rotation = msg.pose.pose.orientation
            self.tf_pub.publish(TFMessage(transforms=[t]))

    def scan_cb(self, msg):
        msg.header.frame_id = self.scan_frame
        self.scan_pub.publish(msg)

    def pc_cb(self, msg):
        msg.header.frame_id = self.livox_frame
        self.pc_pub.publish(msg)

    def imu_cb(self, msg):
        msg.header.frame_id = self.livox_frame
        self.imu_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdomRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
