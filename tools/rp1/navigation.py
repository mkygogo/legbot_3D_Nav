"""Gazebo sensors and ROS interfaces for the RP1 flat navigation simulation."""

import math
import time
from threading import Thread
from xml.etree import ElementTree as ET

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool

SENSOR_POSITION = (0.27, 0.0, 0.53)
# Centers in the new head's MJCF coordinates, measured from its CAD mesh.
HEAD_BODY = 'head_pitch_link'
MID360_MOUNT_POSITION = (0.0, 0.0, 0.135)
# Clear the head shell for steep RTX rays. MuJoCo retains its MID-360 mount.
ISAAC_LIDAR_POSITION = (0.0, 0.0, 0.275)
HEAD_CAMERA_POSITION = (0.079, 0.002, 0.067)
HEAD_CAMERA_FOVY = 55.0
HEAD_CAMERA_WIDTH = 480
HEAD_CAMERA_HEIGHT = 270
# OpenGL's camera axes in the head are -Y and +Z. Optical Y points down.
HEAD_TO_CAMERA_OPTICAL = ((0., -1., 0.), (0., 0., -1.), (1., 0., 0.))
HEAD_JOINTS = ('head_yaw_joint', 'head_pitch_joint')
HEAD_COMMAND_TOPIC = '/rp1/head_command'
HEAD_AVAILABLE_TOPIC = '/rp1/head_available'
# The scanner is inverted for downward coverage. Publish IMU vectors in the
# axes of the head so FAST-LIO starts with a Z-up odometry frame.
MID360_LIDAR_QUAT = (0, 1, 0, 0)  # w, x, y, z
MID360_LIDAR_IN_IMU = (-0.011, 0.02329, -0.04412)
MID360_IMU_POSITION = tuple(position - offset
                            for position, offset in zip(MID360_MOUNT_POSITION, MID360_LIDAR_IN_IMU))
MID360_LIDAR_ROTATION = (1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0)
LIDAR_FRAME = 'rp1_lidar'
IMU_FRAME = 'rp1_lidar_imu'
CAMERA_POSITION = (0.35, 0.0, 0.55)
CAMERA_FRAME = 'rp1_front_camera_optical'
CAMERA_TOPIC = '/rp1/front_camera/image'
SCAN_TOPIC = '/rp1/lidar/scan'
POINT_TOPIC = SCAN_TOPIC + '/points'
IMU_TOPIC = '/rp1/lidar/imu'
COMMAND_TOPIC = '/rp1/cmd_vel'
MANUAL_COMMAND_TOPIC = '/rp1/manual_cmd_vel'
READY_TOPIC = '/rp1/nav_ready'
FALLEN_TOPIC = '/rp1/fallen'
TRUTH_TOPIC = '/rp1/ground_truth'
ZERO = (0.0, 0.0, 0.0)


def add_navigation_sensors(world, base, camera):
    for filename, name in [('imu', 'Imu'), ('sensors', 'Sensors')]:
        plugin = ET.SubElement(world, 'plugin', filename=f'gz-sim-{filename}-system',
                               name=f'gz::sim::systems::{name}')
        if name == 'Sensors':
            ET.SubElement(plugin, 'render_engine').text = 'ogre2'
    pose = ' '.join(map(str, (*SENSOR_POSITION, 0, 0, 0)))
    horizontal_samples, vertical_samples = (480, 24) if camera else (720, 32)
    base.extend(ET.fromstring(f'''
    <sensors>
      <sensor name="rp1_lidar" type="gpu_lidar">
        <pose>{pose}</pose><gz_frame_id>{LIDAR_FRAME}</gz_frame_id>
        <topic>{SCAN_TOPIC}</topic><always_on>true</always_on><update_rate>10</update_rate>
        <lidar>
          <scan>
            <horizontal><samples>{horizontal_samples}</samples><resolution>1</resolution>
              <min_angle>-3.141592654</min_angle><max_angle>3.141592654</max_angle>
            </horizontal>
            <vertical><samples>{vertical_samples}</samples><resolution>1</resolution>
              <min_angle>-0.52</min_angle><max_angle>0.52</max_angle>
            </vertical>
          </scan>
          <range><min>0.1</min><max>25</max><resolution>0.01</resolution></range>
        </lidar>
      </sensor>
      <sensor name="rp1_imu" type="imu">
        <pose>{pose}</pose><gz_frame_id>{IMU_FRAME}</gz_frame_id>
        <topic>{IMU_TOPIC}</topic><always_on>true</always_on><update_rate>200</update_rate>
      </sensor>
    </sensors>'''))
    if camera:
        pose = ' '.join(map(str, (*CAMERA_POSITION, 0, 0, 0)))
        # Intrinsics are shared with legbot_bringup/config/fastlivo2_sim_camera.yaml.
        base.append(ET.fromstring(f'''
        <sensor name="front_camera" type="camera">
          <pose>{pose}</pose><gz_frame_id>{CAMERA_FRAME}</gz_frame_id>
          <topic>{CAMERA_TOPIC}</topic><always_on>true</always_on><update_rate>10</update_rate>
          <camera>
            <horizontal_fov>2.094</horizontal_fov>
            <image><width>640</width><height>360</height><format>R8G8B8</format></image>
            <clip><near>0.1</near><far>25</far></clip>
          </camera>
        </sensor>'''))
    landmarks = [
        ('side_wall', '2 3 1.4 0 0 0', '10 0.2 2.8'),
        ('end_wall', '7 0 1.4 0 0 0', '0.2 6 2.8'),
        ('rear_wall', '-3 0 1.4 0 0 0', '0.2 6 2.8'),
        ('column', '1.8 -2 1.2 0 0 0.35', '0.8 1 2.4'),
    ]
    if camera:
        landmarks.append(('south_wall', '2 -3 1.4 0 0 0', '10 0.2 2.8'))
    for name, pose, size in landmarks:
        world.append(ET.fromstring(f'''
        <model name="{name}">
          <static>true</static><pose>{pose}</pose>
          <link name="body">
            <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
            <visual name="visual"><geometry><box><size>{size}</size></box></geometry></visual>
          </link>
        </model>'''))
    if camera:
        # Contrasting floor marks provide photometric features across the
        # walking lane. Their millimetre thickness leaves the same floor plane.
        floor = world.find("./model[@name='floor']/link")
        colors = ('0.9 0.83 0.25 1', '0.10 0.17 0.28 1', '0.25 0.67 0.81 1')
        for row, y in enumerate((-2.35, -1.35, -0.55, 0.65, 1.5, 2.3)):
            for column in range(9):
                x = 0.75 * column - 0.7 + 0.13 * row
                length = 0.22 + 0.10 * ((row + column) % 3)
                color = colors[(row + 2 * column) % len(colors)]
                floor.append(ET.fromstring(f'''
                <visual name="mark_{row}_{column}">
                  <pose>{x} {y} 0.051 0 0 {0.21 * ((row + column) % 4)}</pose>
                  <geometry><box><size>{length} 0.22 0.002</size></box></geometry>
                  <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
                </visual>'''))


class Navigation(Node):
    def __init__(self):
        super().__init__('rp1_simulation')
        self.command = (-math.inf, ZERO)
        self.last_odom = self.last_cloud = -math.inf
        self.ready = None
        self.ready_pub = self.create_publisher(Bool, READY_TOPIC,
                                               QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.truth = self.create_publisher(Odometry, TRUTH_TOPIC, qos_profile_sensor_data)
        self.create_subscription(Twist, COMMAND_TOPIC, self.receive_command, 1)
        self.create_subscription(Odometry, '/fast_lio/odometry_base', self.receive_odometry,
                                 qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/fast_lio/cloud_registered', self.receive_cloud,
                                 qos_profile_sensor_data)
        self.ros_executor = SingleThreadedExecutor()
        self.ros_executor.add_node(self)
        self.thread = Thread(target=self.spin)
        self.thread.start()

    def spin(self):
        try:
            self.ros_executor.spin()
        except ExternalShutdownException:
            pass

    def receive_command(self, msg):
        command = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.command = (time.monotonic(), command if all(map(math.isfinite, command)) else ZERO)

    def receive_odometry(self, msg):
        point = msg.pose.pose.position
        if msg.header.frame_id == 'odom' and all(map(math.isfinite, (point.x, point.y, point.z))):
            self.last_odom = time.monotonic()

    def receive_cloud(self, msg):
        if msg.header.frame_id == 'odom' and msg.width and msg.height:
            self.last_cloud = time.monotonic()

    def update(self, stamp, root, orientation):
        msg = Odometry()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(
            round(stamp.total_seconds() * 1_000_000_000), 1_000_000_000)
        msg.header.frame_id = 'world'
        msg.child_frame_id = 'rp1_base_truth'
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        p.x, p.y, p.z = map(float, root)
        q.w, q.x, q.y, q.z = orientation
        self.truth.publish(msg)
        received, command = self.command
        ready = time.monotonic() - min(received, self.last_odom, self.last_cloud) <= 0.75
        if ready != self.ready:
            self.ready = ready
            self.ready_pub.publish(Bool(data=ready))
        return command if ready else ZERO

    def close(self):
        self.ros_executor.shutdown()
        self.thread.join()
        self.destroy_node()
        rclpy.try_shutdown()
