"""Publish MuJoCo LiDAR and IMU data through ROS 2 without a renderer."""

from xml.etree import ElementTree as ET

import mujoco
import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster

from navigation import (
    IMU_FRAME, IMU_TOPIC, LIDAR_FRAME, MID360_IMU_POSITION, MID360_LIDAR_QUAT,
    MID360_MOUNT_BODY, MID360_MOUNT_POSITION, POINT_TOPIC, SENSOR_POSITION,
)

SITE = 'navigation_imu_lidar'
MID360_SITE = 'navigation_mid360'
SENSOR_SITE_GROUP = 5
ACCELEROMETER = 'navigation_accelerometer'
GYROSCOPE = 'navigation_gyroscope'


def sim_stamp(seconds):
    sec, nanosec = divmod(round(seconds * 1e9), 1_000_000_000)
    return Time(sec=sec, nanosec=nanosec)


def add_sensors(root, world, mid360=False):
    base = world.find("body[@name='base_link']")
    mount = base.find(f".//body[@name='{MID360_MOUNT_BODY}']") if mid360 else base
    imu_position = MID360_IMU_POSITION if mid360 else SENSOR_POSITION
    ET.SubElement(mount, 'site', name=SITE, pos=' '.join(map(str, imu_position)),
                  size='0.01', group=str(SENSOR_SITE_GROUP))
    if mid360:
        ET.SubElement(mount, 'site', name=MID360_SITE, pos=' '.join(map(str, MID360_MOUNT_POSITION)),
                      quat=' '.join(map(str, MID360_LIDAR_QUAT)),
                      size='0.01', group=str(SENSOR_SITE_GROUP))
        x, y, z = MID360_MOUNT_POSITION
        ET.SubElement(mount, 'geom', name='mid360_housing', type='box', size='0.0325 0.0325 0.030',
                      pos=f'{x} {y} {z - 0.011}', rgba='0.19 0.21 0.23 1', group='2',
                      contype='0', conaffinity='0', mass='0')
    sensors = root.find('sensor')
    ET.SubElement(sensors, 'accelerometer', name=ACCELEROMETER, site=SITE)
    ET.SubElement(sensors, 'gyro', name=GYROSCOPE, site=SITE)


class MujocoSensors:
    def __init__(self, node, model, data, mid360_table=None):
        self.model = model
        self.data = data
        self.site = data.site(SITE)
        self.accel = data.sensor(ACCELEROMETER).data
        self.gyro = data.sensor(GYROSCOPE).data
        self.imu_pub = node.create_publisher(Imu, IMU_TOPIC, qos_profile_sensor_data)
        # Scan world colliders only. Exclude the robot and decorative course markings.
        self.groups = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        self.mid360 = None
        if mid360_table is not None:
            from mujoco_mid360 import Mid360Lidar

            self.mount_broadcaster = TransformBroadcaster(node)
            self.base = data.body('base_link')
            self.mid360 = Mid360Lidar(node, model, data, data.site(MID360_SITE), self.groups,
                                      mid360_table, model.opt.timestep)
            return
        self.cloud_pub = node.create_publisher(PointCloud2, POINT_TOPIC, qos_profile_sensor_data)
        yaw, pitch = np.meshgrid(np.linspace(-np.pi, np.pi, 360, endpoint=False),
                                 np.linspace(-0.65, 0.45, 24))
        self.rays = np.column_stack((np.cos(pitch).ravel() * np.cos(yaw).ravel(),
                                     np.cos(pitch).ravel() * np.sin(yaw).ravel(), np.sin(pitch).ravel()))
        self.geomids = np.empty(len(self.rays), dtype=np.int32)
        self.distances = np.empty(len(self.rays))
        self.fields = [PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                       for i, name in enumerate(('x', 'y', 'z', 'intensity'))]

    def publish_imu(self, seconds):
        imu = Imu(header=Header(stamp=sim_stamp(seconds), frame_id=IMU_FRAME))
        imu.orientation_covariance[0] = -1.0
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = map(float, self.gyro)
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = map(float, self.accel)
        self.imu_pub.publish(imu)

    def publish_mount(self, stamp):
        base_from_world = self.base.xmat.reshape(3, 3).T
        translation = base_from_world @ (self.site.xpos - self.base.xpos)
        rotation = base_from_world @ self.site.xmat.reshape(3, 3)
        quat = np.empty(4)
        mujoco.mju_mat2Quat(quat, rotation.ravel())
        msg = TransformStamped(header=Header(stamp=stamp, frame_id='base'), child_frame_id=IMU_FRAME)
        t, q = msg.transform.translation, msg.transform.rotation
        t.x, t.y, t.z = map(float, translation)
        q.w, q.x, q.y, q.z = map(float, quat)
        self.mount_broadcaster.sendTransform(msg)

    def publish_cloud(self, seconds):
        if self.mid360 is not None:
            return
        world_rays = self.rays @ self.site.xmat.reshape(3, 3).T
        mujoco.mj_multiRay(self.model, self.data, self.site.xpos, world_rays.ravel(),
                           self.groups, True, -1, self.geomids, self.distances, None,
                           len(self.rays), 25.0)
        valid = (self.distances >= 0.1) & (self.distances <= 25.0)
        points = np.zeros((int(valid.sum()), 4), dtype='<f4')
        points[:, :3] = self.rays[valid] * self.distances[valid, None]
        self.cloud_pub.publish(PointCloud2(
            header=Header(stamp=sim_stamp(seconds), frame_id=LIDAR_FRAME),
            height=1, width=len(points), fields=self.fields, point_step=16,
            row_step=points.nbytes, data=points.tobytes(), is_dense=True))
