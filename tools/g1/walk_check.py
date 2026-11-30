"""Command a short G1 walk and measure it using Gazebo pelvis odometry."""

import argparse
import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2


def stamp_seconds(message):
    stamp = message.header.stamp
    return stamp.sec + stamp.nanosec * 1e-9


def odometry_sample(message):
    pose = message.pose.pose
    p, q = pose.position, pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return stamp_seconds(message), p.x, p.y, p.z, yaw


def report_localization(truth, estimates, clouds, start, stop, slam):
    import numpy as np

    truth = np.asarray(truth)
    odom = np.asarray([row for row in estimates if start <= row[0] <= stop])
    cloud_count = sum(start <= stamp <= stop for stamp in clouds)
    if len(odom) < 30 or cloud_count < 30 or odom[-1, 0] - odom[0, 0] < 5:
        raise RuntimeError(f'Incomplete {slam} data during walking ({len(odom)} odometry, {cloud_count} clouds)')
    if not np.isfinite(odom).all():
        raise RuntimeError(f'{slam} reported an invalid pelvis pose')
    positions = np.column_stack([np.interp(odom[:, 0], truth[:, 0], truth[:, i])
                                 for i in (1, 2, 3)])
    anchor = np.searchsorted(truth[:, 0], odom[0, 0])
    yaw = truth[anchor, 4] - odom[0, 4]
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    aligned = (odom[:, 1:4] - odom[0, 1:4]) @ rotation.T + positions[0]
    error = aligned - positions
    xy_rmse = np.sqrt(np.mean(np.sum(error[:, :2] ** 2, axis=1)))
    z_rmse = np.sqrt(np.mean(error[:, 2] ** 2))
    print(f'{slam} walking: {len(odom)} odometry samples, {cloud_count} registered clouds, '
          f'XY RMSE {xy_rmse:.3f} m, Z RMSE {z_rmse:.3f} m.', flush=True)
    if xy_rmse > 0.30 or z_rmse > 0.30:
        raise RuntimeError(f'{slam} did not track the simulated pelvis within 0.30 m RMSE per axis group')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--slam', choices=['fast-lio', 'fast-livo2-lio', 'fast-livo2-livo'])
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('g1_walk_check')
    last_odom = None
    truth, estimates, clouds = [], [], []

    def receive(msg):
        nonlocal last_odom
        last_odom = msg
        if args.slam:
            truth.append(odometry_sample(msg))

    node.create_subscription(Odometry, '/g1/pelvis/odometry', receive, qos_profile_sensor_data)
    if args.slam:
        node.create_subscription(Odometry, '/fast_lio/odometry_base',
                                 lambda msg: estimates.append(odometry_sample(msg)),
                                 qos_profile_sensor_data)
        node.create_subscription(PointCloud2, '/fast_lio/cloud_registered',
                                 lambda msg: clouds.append(stamp_seconds(msg)) if msg.width else None,
                                 qos_profile_sensor_data)
    publisher = node.create_publisher(Twist, '/cmd_vel', 10)
    deadline = time.monotonic() + 60
    start = None
    phase = None
    stand_start = None
    walk_start = None
    stop_start = None
    walk_time = stop_time = None
    last_stamp = None
    min_height = math.inf
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if last_odom is None or not publisher.get_subscription_count():
                continue
            if start is None and args.slam and (not estimates or not clouds):
                continue
            current = stamp_seconds(last_odom)
            if current == last_stamp:
                continue
            if start is None:
                start = current
            elapsed = current - start
            position = last_odom.pose.pose.position
            if not all(map(math.isfinite, (position.x, position.y, position.z))):
                raise RuntimeError('Gazebo reported an invalid pelvis position')
            min_height = min(min_height, position.z)
            if elapsed >= 1:
                if stand_start is None:
                    stand_start = position.x, position.y
                if position.z < 0.45:
                    raise RuntimeError(f'G1 fell at {elapsed:.2f} s (pelvis {position.z:.2f} m)')
            next_phase = 'stand' if elapsed < 4 else 'walk' if elapsed < 10 else 'stop'
            if next_phase != phase:
                phase = next_phase
                print(f'{elapsed:.1f} s: {phase}', flush=True)
                if phase == 'walk':
                    walk_start = position.x, position.y
                    walk_time = current
                if phase == 'stop':
                    stop_start = position.x, position.y
                    stop_time = current
            if last_stamp is None or current - last_stamp >= 0.05:
                command = Twist()
                command.linear.x = 0.5 if phase == 'walk' else 0.0
                publisher.publish(command)
                last_stamp = current
            if elapsed >= 13:
                forward = stop_start[0] - walk_start[0]
                lateral = stop_start[1] - walk_start[1]
                stand_drift = math.dist(stand_start, walk_start)
                stop_drift = math.dist(stop_start, (position.x, position.y))
                print(f'Stand drift {stand_drift:.2f} m, forward {forward:.2f} m, lateral {lateral:+.2f} m, '
                      f'pelvis minimum {min_height:.2f} m, stop displacement {stop_drift:.2f} m.',
                      flush=True)
                if forward < 1.5:
                    raise RuntimeError('G1 failed to walk at least 1.5 m forward')
                if args.slam:
                    report_localization(truth, estimates, clouds, walk_time, stop_time, args.slam)
                return
        raise RuntimeError('Timed out waiting for the Gazebo walking sequence')
    finally:
        if rclpy.ok():
            publisher.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
