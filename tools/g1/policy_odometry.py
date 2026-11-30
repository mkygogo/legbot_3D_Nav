"""Keep the Gazebo spawn velocity transient out of the G1 policy input."""

import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data


def main():
    rclpy.init()
    node = rclpy.create_node('g1_policy_odometry')
    publisher = node.create_publisher(Odometry, '/g1/pelvis/policy_odometry', qos_profile_sensor_data)

    def forward(msg):
        velocity = msg.twist.twist.linear
        if math.hypot(velocity.x, velocity.y, velocity.z) <= 5.0:
            publisher.publish(msg)

    node.create_subscription(Odometry, '/g1/pelvis/odometry', forward, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
