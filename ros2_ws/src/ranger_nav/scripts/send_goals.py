#!/usr/bin/env python3
"""Send manually specified goals to Nav2 and verify Ranger Mini V3 reaches them.

Records the full odometry trace to logs/odom_trace.csv and a machine readable
summary to logs/verification.json.  Exit code 0 means every goal succeeded.
"""
import csv
import json
import math
import os
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

# Goals are expressed in the map frame: (x, y, yaw)
GOALS = [
    (8.0, 2.0, 0.0),
    (9.5, 9.5, math.pi / 2.0),
    (2.5, 9.5, math.pi),
]

STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
    GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
    GoalStatus.STATUS_EXECUTING: 'EXECUTING',
    GoalStatus.STATUS_CANCELING: 'CANCELING',
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
}


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class RangerGoalRunner(Node):
    def __init__(self):
        super().__init__('ranger_goal_runner')
        self.log_dir = os.environ.get('RANGER_LOG_DIR',
                                      '/home/haha_hua/small_car/logs')
        os.makedirs(self.log_dir, exist_ok=True)
        self.csv_path = os.path.join(self.log_dir, 'odom_trace.csv')
        self.csv_file = open(self.csv_path, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(['wall_time_s', 'goal_index', 'x', 'y', 'yaw'])
        self.goal_index = 0
        self.start_time = time.time()
        self.last_feedback_log = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.lifecycle_client = self.create_client(
            Trigger, '/lifecycle_manager_navigation/is_active')
        self.create_subscription(Odometry, 'odom', self.odom_callback, 20)

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.csv_writer.writerow([round(time.time() - self.start_time, 3),
                                  self.goal_index, round(p.x, 4),
                                  round(p.y, 4), round(yaw, 4)])

    def wait_for_nav2(self, timeout=60.0):
        self.get_logger().info('Waiting for /navigate_to_pose action server ...')
        if not self.action_client.wait_for_server(timeout_sec=timeout):
            raise RuntimeError('Nav2 navigate_to_pose action server is not available')
        self.get_logger().info('Waiting for Nav2 lifecycle nodes to become active ...')
        deadline = time.time() + timeout
        while time.time() < deadline:
            if not self.lifecycle_client.wait_for_service(timeout_sec=1.0):
                continue
            request = Trigger.Request()
            future = self.lifecycle_client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
            if future.done() and future.result().success:
                self.get_logger().info('Navigation lifecycle manager is active')
                return
            time.sleep(0.5)
        raise RuntimeError('Nav2 lifecycle manager did not become active')

    def get_map_pose(self, timeout=10.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            try:
                tf = self.tf_buffer.lookup_transform(
                    'map', 'base_link', rclpy.time.Time())
                t = tf.transform.translation
                q = tf.transform.rotation
                return t.x, t.y, yaw_from_quaternion(q)
            except Exception:
                # The TF listener is fed by callbacks, so the node has to spin.
                rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError('TF map -> base_link is not available')

    def run_goal(self, index, x, y, yaw):
        self.goal_index = index + 1
        self.get_logger().info(
            '[goal %d] target: x=%.2f y=%.2f yaw=%.2f' % (index + 1, x, y, yaw))

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        # Zero stamp means "latest" for TF, which works with both wall time and
        # Gazebo /clock simulation time.
        goal.pose.header.stamp = rclpy.time.Time().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        send_future = self.action_client.send_goal_async(
            goal, feedback_callback=self.feedback_callback)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError('goal %d was rejected by Nav2' % (index + 1))
        self.get_logger().info('[goal %d] accepted by Nav2' % (index + 1))

        started = time.time()
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=180.0)
        if not result_future.done():
            goal_handle.cancel_goal_async()
            raise RuntimeError('goal %d timed out' % (index + 1))

        wrapped = result_future.result()
        elapsed = time.time() - started
        status = wrapped.status
        status_name = STATUS_NAMES.get(status, str(status))
        self.get_logger().info(
            '[goal %d] result: %s after %.1f s' % (index + 1, status_name, elapsed))

        time.sleep(0.5)
        fx, fy, fyaw = self.get_map_pose()
        dist_error = math.hypot(fx - x, fy - y)
        yaw_error = abs(angle_diff(fyaw, yaw))
        self.get_logger().info(
            '[goal %d] final pose in map: x=%.3f y=%.3f yaw=%.3f; '
            'error: %.3f m, %.3f rad' % (index + 1, fx, fy, fyaw,
                                         dist_error, yaw_error))
        return {
            'goal': index + 1,
            'target': {'x': x, 'y': y, 'yaw': yaw},
            'final_pose': {'x': fx, 'y': fy, 'yaw': fyaw},
            'position_error_m': dist_error,
            'yaw_error_rad': yaw_error,
            'status': status_name,
            'duration_s': elapsed,
            'success': status == GoalStatus.STATUS_SUCCEEDED
                       and dist_error <= 0.30 and yaw_error <= 0.30,
        }

    def feedback_callback(self, msg):
        now = time.time()
        if now - self.last_feedback_log < 1.0:
            return
        self.last_feedback_log = now
        fb = msg.feedback
        self.get_logger().info(
            '[goal %d feedback] distance_remaining=%.2f m, '
            'navigation_time=%.1f s, recoveries=%d'
            % (self.goal_index, fb.distance_remaining,
               fb.navigation_time.sec + fb.navigation_time.nanosec / 1e9,
               fb.number_of_recoveries))


def main():
    import argparse
    parser = argparse.ArgumentParser(description='Send waypoint goals to Nav2')
    parser.add_argument('--single', action='store_true', help='Only run the first waypoint')
    parser.add_argument('--goal', nargs=3, type=float, metavar=('X', 'Y', 'YAW'),
                        help='Custom single goal: x y yaw')
    args, unknown = parser.parse_known_args()

    goals_to_run = list(GOALS)
    if args.goal:
        goals_to_run = [(args.goal[0], args.goal[1], args.goal[2])]
    elif args.single:
        goals_to_run = [GOALS[0]]

    rclpy.init()
    node = RangerGoalRunner()
    results = []
    overall_success = False
    try:
        node.wait_for_nav2()
        node.get_logger().info('Nav2 action server is ready')
        node.get_map_pose()
        node.get_logger().info('Initial map pose acquired')
        for index, (x, y, yaw) in enumerate(goals_to_run):
            results.append(node.run_goal(index, x, y, yaw))
        overall_success = all(r['success'] for r in results)
    except Exception as exc:
        node.get_logger().error('navigation verification failed: %s' % exc)
    finally:
        node.csv_file.flush()
        node.csv_file.close()
        summary = {
            'goals': results,
            'overall_success': overall_success,
            'odom_trace': node.csv_path,
        }
        with open(os.path.join(node.log_dir, 'verification.json'), 'w') as f:
            json.dump(summary, f, indent=2)
        node.get_logger().info('verification summary: %s'
                               % os.path.join(node.log_dir, 'verification.json'))
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(0 if overall_success else 1)


if __name__ == '__main__':
    main()
