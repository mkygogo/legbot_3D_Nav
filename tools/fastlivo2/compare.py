#!/usr/bin/env python3
"""Compare replayed Legbot odometry against the Gazebo truth in its sensor bag."""
import argparse
import json

from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation


def odometry_from_bag(path):
    truth = '/Odometry_gazebo'
    baseline = '/fast_lio/odometry_base'
    rows = {truth: [], baseline: []}
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id='mcap'), ConverterOptions('', ''))
    reader.set_filter(StorageFilter(topics=[*rows, '/clock']))
    sim_time = float('nan')
    while reader.has_next():
        topic, payload, _ = reader.read_next()
        if topic == '/clock':
            clock = deserialize_message(payload, Clock).clock
            sim_time = clock.sec + clock.nanosec * 1e-9
            continue
        msg = deserialize_message(payload, Odometry)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        rows[topic].append([stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w, sim_time])
    return tuple(sorted_samples(np.array(rows[topic])) for topic in (truth, baseline))


def sorted_samples(rows):
    if rows.ndim != 2 or len(rows) < 2:
        raise ValueError('at least two odometry samples are needed per trajectory')
    order = rows[np.argsort(rows[:, 0])]
    return order[np.r_[True, np.diff(order[:, 0]) > 0]]


def estimate_rows(path):
    rows = sorted_samples(np.loadtxt(path))
    # URDF: base->trunk is identity; livox_mount + livox_imu_joint gives this lever arm.
    rows[:, 1:4] -= Rotation.from_quat(rows[:, 4:8]).apply([0.161, 0.02329, 0.10588])
    return rows


def compare(truth, estimates, start, end):
    aligned = estimates[(estimates[:, 0] >= start) & (estimates[:, 0] <= end)]
    time = aligned[:, 0]
    truth_positions = np.column_stack([np.interp(time, truth[:, 0], truth[:, i]) for i in range(1, 4)])
    # Align position and heading once. Keep the measured vertical axis and drift.
    anchor = np.searchsorted(truth[:, 0], time[0]).clip(0, len(truth) - 1)
    origin_yaw = Rotation.from_quat(truth[anchor, 4:8]).as_euler('xyz')[2]
    estimate_yaw = Rotation.from_quat(aligned[0, 4:8]).as_euler('xyz')[2]
    positions = Rotation.from_euler('z', origin_yaw - estimate_yaw).apply(
        aligned[:, 1:4] - aligned[0, 1:4]) + truth_positions[0]
    error = positions - truth_positions
    metrics = dict(samples=len(time), odometry_hz=round((len(time)-1)/(time[-1]-time[0]), 2),
                xy_rmse_m=round(float(np.sqrt(np.mean(np.sum(error[:, :2]**2, axis=1)))), 3),
                z_rmse_m=round(float(np.sqrt(np.mean(error[:, 2]**2))), 3),
                final_z_error_m=round(float(error[-1, 2]), 3))
    if aligned.shape[1] > 8:
        lag = aligned[:, 8] - time
        valid = lag[np.isfinite(lag) & (lag >= 0)]
        if valid.size:
            metrics['observed_sim_lag_p95_ms'] = round(float(np.percentile(valid, 95) * 1000), 1)
    return metrics


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bag', help='MCAP bag with /Odometry_gazebo and /fast_lio/odometry_base')
    parser.add_argument('estimates', nargs='+', metavar='NAME=FILE',
                        help='FAST-LIVO2 IMU odometry in time x y z qx qy qz qw format')
    args = parser.parse_args()
    truth, baseline = odometry_from_bag(args.bag)
    modes = {'fast-lio': baseline}
    for estimate in args.estimates:
        name, path = estimate.split('=', 1)
        modes[name] = estimate_rows(path)
    start = max(rows[0, 0] for rows in [truth, *modes.values()]) + 1
    end = min(rows[-1, 0] for rows in [truth, *modes.values()])
    if end <= start or any(np.count_nonzero((v[:, 0] >= start) & (v[:, 0] <= end)) < 2
                           for v in modes.values()):
        raise RuntimeError('the recordings do not have a common usable interval')
    pos = lambda t: np.array([np.interp(t, truth[:, 0], truth[:, i]) for i in range(1,4)])
    print(json.dumps(dict(
        start_sim_s=round(start, 3), end_sim_s=round(end, 3),
        truth_xy_displacement_m=round(float(np.linalg.norm((pos(end) - pos(start))[:2])), 3),
        results={name: compare(truth, rows, start, end) for name, rows in modes.items()}), indent=2))


if __name__ == '__main__':
    main()
