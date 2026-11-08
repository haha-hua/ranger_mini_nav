#!/usr/bin/env python3
"""Goal tap monitor - run in a spare terminal while clicking goals in RViz.

Prints every /goal_pose received and the Nav2 navigation outcome, so a failed
tap can be attributed immediately (goal rejected / planner failed / controller
aborted / goal reached).
"""
import math

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.action.client import ClientGoalHandle
from rclpy.node import Node
from rclpy.qos import QoSProfile


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class GoalMonitor(Node):
    def __init__(self):
        super().__init__('goal_monitor')
        self.create_subscription(
            __import__('geometry_msgs.msg', fromlist=['PoseStamped']).PoseStamped,
            '/goal_pose', self.on_goal, QoSProfile(depth=10))
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.get_logger().info('Monitoring /goal_pose - tap goals in RViz now')

    def on_goal(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_of(msg.pose.pose.orientation)
        self.get_logger().info(
            'TAP received: x=%.2f y=%.2f yaw=%.2f (frame=%s, stamp=%d.%d)'
            % (p.x, p.y, yaw, msg.header.frame_id,
               msg.header.stamp.sec, msg.header.stamp.nanosec))
        goal = NavigateToPose.Goal()
        goal.pose = msg
        if not self.client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error('navigate_to_pose action server NOT available')
            return
        send = self.client.send_goal_async(goal)
        send.add_done_callback(self.on_response)

    def on_response(self, future):
        handle: ClientGoalHandle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error('GOAL REJECTED by bt_navigator')
            return
        self.get_logger().info('goal accepted, navigating ...')
        result = handle.get_result_async()
        result.add_done_callback(self.on_result)

    def on_result(self, future):
        wrapped = future.result()
        name = {4: 'SUCCEEDED', 5: 'ABORTED', 6: 'CANCELED'}.get(
            wrapped.status, str(wrapped.status))
        log = self.get_logger().info if wrapped.status == 4 \
            else self.get_logger().error
        log('navigation result: %s' % name)


def main():
    rclpy.init()
    node = GoalMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
