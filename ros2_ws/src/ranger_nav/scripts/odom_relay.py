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
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, PointCloud2, Imu
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped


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
        self.declare_parameter('lidar_z_offset', 0.42)
        self.declare_parameter('publish_tf', False)  # TF is published by FAST-LIO (lidar_odom -> base_link)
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

        self.odom_pub = self.create_publisher(
            Odometry, self.get_parameter('odom_out').value, 30)

        # Relay FAST-LIO /Odometry to /odom for Nav2 consumption
        self.create_subscription(
            Odometry, '/Odometry', self.fastlio_cb, 30)

        if not self.relay_raw_sensors:
            self.create_subscription(
                Odometry, self.get_parameter('wheel_odom_topic').value, self.wheel_odom_cb, 30)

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
            bz = msg.pose.pose.position.z + self.lidar_z_offset + dz
            msg.pose.pose.position.x = bx
            msg.pose.pose.position.y = by
            msg.pose.pose.position.z = bz

            # Populate real-time robot velocity (FAST-LIO leaves twist == 0!)
            now_s = self.get_clock().now().nanoseconds * 1e-9
            yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
            stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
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
        rclpy.shutdown()


if __name__ == '__main__':
    main()
