#!/usr/bin/env python3
"""Record a replayed FAST-LIVO2 trajectory in the format read by compare.py."""
import argparse

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('record_fastlivo2_estimate')
    sim_time = float('nan')
    try:
        with open(args.output, 'w', buffering=1) as stream:
            def on_clock(msg):
                nonlocal sim_time
                sim_time = seconds(msg.clock)

            def on_odom(msg):
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
                print(seconds(msg.header.stamp), p.x, p.y, p.z,
                      q.x, q.y, q.z, q.w, sim_time, file=stream)

            node.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data)
            node.create_subscription(Odometry, '/fast_livo/odometry_sensor', on_odom, 100)
            try:
                rclpy.spin(node)
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
