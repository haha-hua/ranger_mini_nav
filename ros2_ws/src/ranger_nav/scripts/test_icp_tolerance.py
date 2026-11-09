#!/usr/bin/env python3
"""测定当前 ICP 定位节点的最大容差范围:
测试不同平移偏差与角度偏差下，ICP 是否能成功收敛、收敛得分及最终位姿残差.
"""

import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_ros import Buffer, TransformListener


def yaw_to_quaternion(yaw_deg):
    yaw = math.radians(yaw_deg)
    return {
        'x': 0.0,
        'y': 0.0,
        'z': math.sin(yaw / 2.0),
        'w': math.cos(yaw / 2.0)
    }


class ToleranceTester(Node):
    def __init__(self):
        super().__init__('icp_tolerance_tester')
        self.set_parameters([
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)
        ])
        self.pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def test_pose(self, offset_x, offset_y, offset_yaw_deg):
        # 真值位置约为 (2.0, 2.0, yaw=0.0)
        true_x, true_y = 2.0, 2.0
        test_x = true_x + offset_x
        test_y = true_y + offset_y

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = test_x
        msg.pose.pose.position.y = test_y
        msg.pose.pose.position.z = 0.0
        q = yaw_to_quaternion(offset_yaw_deg)
        msg.pose.pose.orientation.x = q['x']
        msg.pose.pose.orientation.y = q['y']
        msg.pose.pose.orientation.z = q['z']
        msg.pose.pose.orientation.w = q['w']

        # 发布 3 次确保收到
        for _ in range(3):
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)

        # 持续 spin 1.5 秒让 TF 监听器持续接收 /tf 并等待 ICP 计算完毕
        start_t = time.time()
        while time.time() - start_t < 1.5:
            rclpy.spin_once(self, timeout_sec=0.05)

        # 检查解算后小车在 map 中的估计位姿
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            est_x = t.transform.translation.x
            est_y = t.transform.translation.y
            pos_err = math.hypot(est_x - true_x, est_y - true_y)
            return True, pos_err, (est_x, est_y)
        except Exception as e:
            # 尝试 lookup_transform 即使带最新时间
            try:
                t = self.tf_buffer.lookup_transform('map', 'base_link', self.get_clock().now())
                est_x = t.transform.translation.x
                est_y = t.transform.translation.y
                pos_err = math.hypot(est_x - true_x, est_y - true_y)
                return True, pos_err, (est_x, est_y)
            except Exception as e2:
                return False, 999.0, (0.0, 0.0)


def main():
    rclpy.init()
    node = ToleranceTester()
    time.sleep(2.0)

    print("=" * 70)
    print(">>> 开始测定当前 3D 点云 ICP 初始位姿容差边界 <<<")
    print("=" * 70)

    # 1. 纯平移偏差测试 (角度偏差 0)
    print("\n--- 1. 纯平移偏差测试 (角度偏差 0°) ---")
    trans_offsets = [0.2, 0.5, 0.8, 1.0, 1.2, 1.5, 2.0, 2.5]
    for d in trans_offsets:
        ok, err, pos = node.test_pose(d, 0.0, 0.0)
        status = "✓ 成功救回 (精准对齐)" if err < 0.15 else "✗ 救不回 (配准发散)"
        print(f"  给入偏差: +{d:.1f}m -> 结果: {status:22s} | 最终定位残差: {err:.3f}m")

    # 2. 纯角度偏差测试 (平移偏差 0)
    print("\n--- 2. 纯角度偏差测试 (平移偏差 0m) ---")
    yaw_offsets = [15.0, 30.0, 45.0, 60.0, 90.0, 180.0]
    for deg in yaw_offsets:
        ok, err, pos = node.test_pose(0.0, 0.0, deg)
        status = "✓ 成功救回 (精准对齐)" if err < 0.15 else "✗ 救不回 (配准发散)"
        print(f"  给入偏差: {deg:5.1f}° -> 结果: {status:22s} | 最终定位残差: {err:.3f}m")

    # 3. 复合偏差测试 (平移 + 角度同时偏差)
    print("\n--- 3. 复合偏差测试 (平移与角度同时偏差) ---")
    combo_tests = [
        (0.5, 0.0, 20.0),
        (0.8, 0.0, 30.0),
        (1.0, 0.0, 30.0),
        (1.2, 0.0, 45.0),
        (1.5, 0.0, 45.0),
    ]
    for dx, dy, deg in combo_tests:
        ok, err, pos = node.test_pose(dx, dy, deg)
        status = "✓ 成功救回 (精准对齐)" if err < 0.15 else "✗ 救不回 (配准发散)"
        print(f"  给入偏差: +{dx:.1f}m, {deg:4.1f}° -> 结果: {status:22s} | 最终定位残差: {err:.3f}m")

    print("\n" + "=" * 70)
    print("测试完毕！")
    print("=" * 70)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
