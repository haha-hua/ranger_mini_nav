#!/usr/bin/env python3
"""Republish Ignition DiffDrive odometry and lidar in the standard ROS frames.

The Fortress (gz-sim 6) DiffDrive system hard-codes model-scoped frame names
('<model>/odom' -> '<model>/base_link'), and the gpu_lidar publishes scans
with a scoped sensor frame ('<model>/base_link/lidar'). This node does what
the Gazebo Classic diff drive plugin does for ROS 2: republish the Odometry
message with the standard 'odom'/'base_link' frames, broadcast the
odom->base_link TF, and rewrite the LaserScan frame_id to 'laser_link'.
"""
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
        self.declare_parameter('publish_tf', False)  # TF is published by FAST-LIO (lidar_odom -> base_link)
        self.declare_parameter('scan_frame', 'laser_link')
        self.declare_parameter('scan_in', '/scan_raw')
        self.declare_parameter('scan_out', '/scan')
        self.declare_parameter('livox_frame', 'livox_frame')
        self.declare_parameter('pc_in', '/livox/lidar/pointcloud_raw')
        self.declare_parameter('pc_out', '/livox/lidar/pointcloud')
        self.declare_parameter('imu_in', '/livox/imu_raw')
        self.declare_parameter('imu_out', '/livox/imu')

        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.publish_tf = self.get_parameter('publish_tf').value
        self.scan_frame = self.get_parameter('scan_frame').value
        self.livox_frame = self.get_parameter('livox_frame').value

        self.odom_pub = self.create_publisher(
            Odometry, self.get_parameter('odom_out').value, 30)
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 30)
        self.create_subscription(
            Odometry, self.get_parameter('odom_in').value, self.cb, 30)

        # Also relay FAST-LIO /Odometry to /odom if /Odometry is active
        self.create_subscription(
            Odometry, '/Odometry', self.fastlio_cb, 30)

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

    def fastlio_cb(self, msg):
        # Relay FAST-LIO odometry to /odom for Nav2 consumption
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
