"""Forward fresh SCAN commands to the G1 simulation policy."""

import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String


class ScanVelocity(Node):
    def __init__(self):
        super().__init__('g1_scan_velocity')
        self.command = Twist()
        self.last_command = self.last_odom = self.last_cloud = -math.inf
        self.policy_active = False
        self.ready = None
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ready_pub = self.create_publisher(Bool, '/g1/nav_ready', latched)
        self.create_subscription(String, '/g1/locomotion/active_policy', self.receive_policy, latched)
        self.create_subscription(Twist, '/g1/scan_cmd_vel', self.receive_command, 10)
        self.create_subscription(Odometry, '/fast_lio/odometry_base', self.receive_odometry,
                                 qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/fast_lio/cloud_registered', self.receive_cloud,
                                 qos_profile_sensor_data)
        self.create_timer(0.025, self.forward)

    def receive_command(self, msg):
        if all(math.isfinite(v) for v in (msg.linear.x, msg.linear.y, msg.angular.z)):
            self.command = msg
            self.last_command = time.monotonic()
        else:
            self.last_command = -math.inf

    def receive_odometry(self, msg):
        if msg.header.frame_id == 'odom':
            self.last_odom = time.monotonic()

    def receive_cloud(self, msg):
        if msg.header.frame_id == 'odom' and msg.width and msg.height:
            self.last_cloud = time.monotonic()

    def receive_policy(self, msg):
        self.policy_active = msg.data == 'walk'

    def forward(self):
        age = time.monotonic() - min(self.last_command, self.last_odom, self.last_cloud)
        ready = self.policy_active and age <= 0.5 and self.publisher.get_subscription_count() > 0
        if ready != self.ready:
            self.ready = ready
            self.ready_pub.publish(Bool(data=ready))
        self.publisher.publish(self.command if ready else Twist())


def main():
    rclpy.init()
    node = ScanVelocity()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publisher.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
