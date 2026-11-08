#!/usr/bin/env python3
"""Kinematic + 2D lidar simulator for Ranger Mini V3 navigation validation.

The real Ranger Mini V3 is driven through the CAN interface (ranger_base_node).
When no hardware is attached, this node reproduces the same ROS interface the
navigation stack expects:
  - subscribes /cmd_vel (geometry_msgs/Twist)
  - publishes /odom and TF odom -> base_link
  - publishes /scan (sensor_msgs/LaserScan) by ray casting the saved map
The laser is mounted 0.25 m in front of base_link, matching the URDF.
"""
import math
import os
import signal

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

LIDAR_BEAMS = 360
LIDAR_RANGE_MAX = 10.0
LIDAR_RANGE_MIN = 0.12


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()

    # Parse the P5 header, skipping comments.
    tokens = []
    i = 0
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            i = data.index(b'\n', i) + 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    i += 1  # single whitespace separating header and raster

    width, height = int(tokens[1]), int(tokens[2])
    maxval = int(tokens[3])
    if maxval > 255:
        raise RuntimeError('16-bit PGM is not supported')
    raster = np.frombuffer(data[i:i + width * height], dtype=np.uint8)
    return raster.reshape(height, width)


class RangerSimBase(Node):
    def __init__(self):
        super().__init__('ranger_sim_base')

        self.declare_parameter('initial_x', 2.0)
        self.declare_parameter('initial_y', 2.0)
        self.declare_parameter('initial_yaw', 0.0)
        self.declare_parameter('laser_offset_x', 0.25)
        self.declare_parameter('laser_offset_y', 0.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('laser_frame', 'laser_link')
        self.declare_parameter('odom_rate', 30.0)
        self.declare_parameter('scan_rate', 10.0)
        self.declare_parameter('cmd_timeout', 0.5)
        default_map = os.path.join(
            get_package_share_directory('ranger_nav'), 'maps', 'ranger_map.yaml')
        self.declare_parameter('map_yaml', default_map)

        self.x = float(self.get_parameter('initial_x').value)
        self.y = float(self.get_parameter('initial_y').value)
        self.yaw = float(self.get_parameter('initial_yaw').value)
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.laser_frame = self.get_parameter('laser_frame').value
        self.laser_dx = float(self.get_parameter('laser_offset_x').value)
        self.laser_dy = float(self.get_parameter('laser_offset_y').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)

        map_yaml = self.get_parameter('map_yaml').value
        with open(map_yaml, 'r') as f:
            meta = yaml.safe_load(f)
        image_path = meta['image']
        if not os.path.isabs(image_path):
            image_path = os.path.join(os.path.dirname(map_yaml), image_path)
        pgm = read_pgm(image_path)
        # PGM row 0 is the top of the image; flip so row 0 is world y = origin.
        self.grid = np.flipud(pgm)
        self.resolution = float(meta['resolution'])
        self.origin_x = float(meta['origin'][0])
        self.origin_y = float(meta['origin'][1])
        self.grid_h, self.grid_w = self.grid.shape

        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.last_cmd_time = self.get_clock().now()

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.scan_pub = self.create_publisher(LaserScan, 'scan', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)

        self.last_update = self.get_clock().now()
        self.create_timer(1.0 / 50.0, self.integrate)
        self.create_timer(1.0 / float(self.get_parameter('odom_rate').value),
                          self.publish_odom)
        self.create_timer(1.0 / float(self.get_parameter('scan_rate').value),
                          self.publish_scan)

        self.get_logger().info(
            'Ranger Mini V3 simulator started at (%.2f, %.2f, %.2f rad), map=%s'
            % (self.x, self.y, self.yaw, image_path))

    def cmd_vel_callback(self, msg):
        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.wz = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def integrate(self):
        now = self.get_clock().now()
        dt = (now - self.last_update).nanoseconds / 1e9
        self.last_update = now
        if dt <= 0.0 or dt > 0.2:
            return
        if (now - self.last_cmd_time).nanoseconds / 1e9 > self.cmd_timeout:
            self.vx = self.vy = self.wz = 0.0

        cos_yaw = math.cos(self.yaw)
        sin_yaw = math.sin(self.yaw)
        self.x += (self.vx * cos_yaw - self.vy * sin_yaw) * dt
        self.y += (self.vx * sin_yaw + self.vy * cos_yaw) * dt
        self.yaw = math.atan2(math.sin(self.yaw + self.wz * dt),
                              math.cos(self.yaw + self.wz * dt))

    def publish_odom(self):
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        odom.pose.covariance[0] = 1e-3
        odom.pose.covariance[7] = 1e-3
        odom.pose.covariance[35] = 1e-3
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.linear.y = self.vy
        odom.twist.twist.angular.z = self.wz
        odom.twist.covariance[0] = 1e-3
        odom.twist.covariance[7] = 1e-3
        odom.twist.covariance[35] = 1e-3
        self.odom_pub.publish(odom)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.odom_frame
        tf_msg.child_frame_id = self.base_frame
        tf_msg.transform.translation.x = self.x
        tf_msg.transform.translation.y = self.y
        tf_msg.transform.rotation = odom.pose.pose.orientation
        self.tf_broadcaster.sendTransform(tf_msg)

    def publish_scan(self):
        stamp = self.get_clock().now().to_msg()
        laser_x = self.x + self.laser_dx * math.cos(self.yaw) \
            - self.laser_dy * math.sin(self.yaw)
        laser_y = self.y + self.laser_dx * math.sin(self.yaw) \
            + self.laser_dy * math.cos(self.yaw)

        inc = 2.0 * math.pi / LIDAR_BEAMS
        angles = self.yaw - math.pi + np.arange(LIDAR_BEAMS) * inc
        steps = np.arange(LIDAR_RANGE_MIN, LIDAR_RANGE_MAX + 0.001, 0.03)

        xs = laser_x + np.cos(angles)[:, None] * steps[None, :]
        ys = laser_y + np.sin(angles)[:, None] * steps[None, :]
        ix = ((xs - self.origin_x) / self.resolution).astype(np.int32)
        iy = ((ys - self.origin_y) / self.resolution).astype(np.int32)
        valid = (ix >= 0) & (ix < self.grid_w) & (iy >= 0) & (iy < self.grid_h)

        hits = np.zeros_like(valid)
        hits[valid] = self.grid[iy[valid], ix[valid]] < 128
        found = hits.any(axis=1)
        first = np.argmax(hits, axis=1)
        ranges = np.where(found, steps[first], LIDAR_RANGE_MAX)
        ranges[found] += np.random.normal(0.0, 0.01, int(found.sum()))
        ranges = np.clip(ranges, LIDAR_RANGE_MIN, LIDAR_RANGE_MAX)

        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = self.laser_frame
        scan.angle_min = -math.pi
        scan.angle_max = math.pi - inc
        scan.angle_increment = inc
        scan.time_increment = 0.0
        scan.scan_time = 1.0 / float(self.get_parameter('scan_rate').value)
        scan.range_min = LIDAR_RANGE_MIN
        scan.range_max = LIDAR_RANGE_MAX
        scan.ranges = ranges.astype(np.float32).tolist()
        self.scan_pub.publish(scan)


def main():
    rclpy.init()

    def handle_sigterm(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, handle_sigterm)

    node = RangerSimBase()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            # The context can already be down when launch sends SIGINT/SIGTERM.
            pass


if __name__ == '__main__':
    main()
