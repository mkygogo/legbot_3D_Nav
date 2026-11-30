"""Check the RViz goal interface, SCAN trajectories, and physical stops in Gazebo."""

import math
import time

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from scan_planner.msg import Bspline
from sensor_msgs.msg import PointCloud2

from walk_check import odometry_sample


def rotate(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c * x - s * y, s * x + c * y


class ScanCheck(Node):
    def __init__(self):
        super().__init__('g1_scan_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.truth = self.odom = self.ack = None
        self.clouds = self.trajectories = 0
        self.command_speed = math.inf
        self.goals = self.create_publisher(PoseStamped, '/scan/goal', 10)
        self.create_subscription(Odometry, '/g1/pelvis/odometry',
                                 lambda msg: setattr(self, 'truth', odometry_sample(msg)),
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/fast_lio/odometry_base',
                                 lambda msg: setattr(self, 'odom', odometry_sample(msg)),
                                 qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/scan/goal_stop_ack',
                                 lambda msg: setattr(self, 'ack', msg), 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.create_subscription(Bspline, '/scan/planning/bspline', self.on_trajectory,
                                 qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/fast_lio/cloud_registered', self.on_cloud,
                                 qos_profile_sensor_data)

    def on_cloud(self, msg):
        self.clouds += bool(msg.width and msg.height)

    def on_trajectory(self, _msg):
        self.trajectories += 1

    def on_command(self, msg):
        self.command_speed = max(abs(msg.linear.x), abs(msg.linear.y), abs(msg.angular.z))

    def wait_until(self, condition, seconds, description):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.truth and self.truth[3] < 0.45:
                raise RuntimeError('G1 fell while running the SCAN check')
            if condition():
                return
        raise RuntimeError(f'Timed out waiting for {description}')

    def walk_to(self, forward, lateral, timeout=30):
        _, x, y, _, yaw = self.odom
        _, truth_x, truth_y, _, truth_yaw = self.truth
        dx, dy = rotate(forward, lateral, yaw)
        target_dx, target_dy = rotate(forward, lateral, truth_yaw)
        goal = PoseStamped()
        goal.header.frame_id = 'odom'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = x + dx, y + dy
        goal.pose.orientation.w = 1.0
        trajectories = self.trajectories
        print(f'Goal at ({goal.pose.position.x:.2f}, {goal.pose.position.y:.2f}) in odom.', flush=True)
        self.goals.publish(goal)
        self.wait_until(lambda: self.ack and self.ack.header.stamp == goal.header.stamp,
                        timeout, 'SCAN goal stop acknowledgement')
        if self.trajectories <= trajectories:
            raise RuntimeError('No SCAN trajectory received')
        self.wait_until(lambda: self.command_speed < 0.001, 4, 'a zero velocity command')
        stop_time = self.truth[0]
        self.wait_until(lambda: self.truth[0] >= stop_time + 1.0, 5, 'deceleration after the goal')
        _, stop_x, stop_y, _, _ = self.truth
        self.wait_until(lambda: self.truth[0] >= stop_time + 2.0, 5, 'standing after the goal')
        _, final_x, final_y, _, _ = self.truth
        error = math.hypot(final_x - truth_x - target_dx, final_y - truth_y - target_dy)
        drift = math.hypot(final_x - stop_x, final_y - stop_y)
        print(f'Goal reached. Gazebo XY error {error:.2f} m; stopped drift {drift:.2f} m.',
              flush=True)
        if math.hypot(final_x - truth_x, final_y - truth_y) < 1 or error > 0.50 or drift > 0.15:
            raise RuntimeError('G1 did not reach the point and stand within the test tolerance')


def main():
    rclpy.init()
    node = ScanCheck()
    try:
        node.wait_until(lambda: node.truth and node.odom and node.clouds >= 15 and
                        node.goals.get_subscription_count() >= 2, 45, 'FAST-LIO and SCAN readiness')
        node.walk_to(2.2, 0.35)
        node.walk_to(1.45, -0.65)
        node.walk_to(-1.65, 0.75)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
