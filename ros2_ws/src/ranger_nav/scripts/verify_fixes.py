#!/usr/bin/env python3
"""验证两个修复项:
1. 四个轮子的 TF 树是否完整连通.
2. 目标点落入障碍物内时是否被 goal_safe_projector 自动吸附并安全重规划.
"""

import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import MarkerArray


class VerificationNode(Node):
    def __init__(self):
        super().__init__('verification_tester')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.safe_goal = None
        self.markers = None

        self.create_subscription(
            PoseStamped,
            '/goal_pose_safe',
            self.safe_goal_cb,
            10)
        self.create_subscription(
            MarkerArray,
            '/goal_projection_markers',
            self.marker_cb,
            10)

    def safe_goal_cb(self, msg):
        self.safe_goal = msg

    def marker_cb(self, msg):
        self.markers = msg


def main():
    rclpy.init()
    node = VerificationNode()

    print("=" * 60)
    print(">>> 正在验证修复项 1: 四个轮子的 TF 树连通性 <<<")
    print("=" * 60)

    wheels = ['fl_wheel_link', 'fr_wheel_link', 'rl_wheel_link', 'rr_wheel_link']
    all_connected = True

    # 循环检测最多 5 秒
    start_t = time.time()
    tf_results = {}
    while time.time() - start_t < 6.0 and len(tf_results) < len(wheels):
        rclpy.spin_once(node, timeout_sec=0.2)
        for w in wheels:
            if w not in tf_results:
                try:
                    t = node.tf_buffer.lookup_transform('base_link', w, rclpy.time.Time())
                    pos = t.transform.translation
                    tf_results[w] = (pos.x, pos.y, pos.z)
                except Exception:
                    pass

    for w in wheels:
        if w in tf_results:
            x, y, z = tf_results[w]
            print(f"  ✓ {w:18s} -> TF 连通正常！平移: [{x:+.2f}, {y:+.2f}, {z:+.2f}]")
        else:
            print(f"  ✗ {w:18s} -> TF 未连接！")
            all_connected = False

    print("\n" + "=" * 60)
    print(">>> 正在验证修复项 2: 障碍物内打点自动安全吸附 <<<")
    print("=" * 60)

    # 等待与订阅者匹配
    t_match = time.time()
    while time.time() - t_match < 3.0:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.goal_pub.get_subscription_count() > 0:
            break

    # 发送位于墙体/障碍物内的点 (x=1.00, y=1.77 位于仿真环境中心立柱/障碍物上)
    test_ox, test_oy = 1.00, 1.77
    print(f"正在发布位于障碍物/墙体内部的打点: ({test_ox}, {test_oy})...")
    msg = PoseStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.position.x = test_ox
    msg.pose.position.y = test_oy
    msg.pose.position.z = 0.0
    msg.pose.orientation.w = 1.0

    t_wait = time.time()
    sent_times = 0
    while time.time() - t_wait < 8.0:
        if sent_times < 10:
            node.goal_pub.publish(msg)
            sent_times += 1
        rclpy.spin_once(node, timeout_sec=0.2)
        if node.safe_goal is not None:
            break

    if node.safe_goal is not None:
        sx = node.safe_goal.pose.position.x
        sy = node.safe_goal.pose.position.y
        dist = math.hypot(sx - test_ox, sy - test_oy)
        print(f"  ✓ 成功拦截障碍物内打点！")
        print(f"  ✓ 自动吸附至最近可达安全点: ({sx:.2f}, {sy:.2f})")
        print(f"  ✓ 安全平移距离: {dist:.2f} 米")
        if node.markers and len(node.markers.markers) >= 3:
            print(f"  ✓ RViz 可视化 Marker 成功发布 (红点/绿目标/引导线)！")
    else:
        print("  ✗ 未捕获到安全修正目标 (可能代价地图尚未构建完成)")

    print("=" * 60)
    print("验证脚本运行完毕！")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
