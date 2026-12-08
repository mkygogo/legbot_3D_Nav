"""Run RP1 with SLAM, optional SCAN navigation, and the Web console."""

from pathlib import Path
import math

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, Shutdown,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, ROSTimer, SetUseSimTime
import yaml
import numpy as np

from navigation import (
    CAMERA_FRAME, CAMERA_POSITION, CAMERA_TOPIC, COMMAND_TOPIC, IMU_FRAME, IMU_TOPIC,
    HEAD_CAMERA_FOVY, HEAD_CAMERA_HEIGHT, HEAD_CAMERA_POSITION, HEAD_CAMERA_WIDTH,
    HEAD_TO_CAMERA_OPTICAL, LIDAR_FRAME, MANUAL_COMMAND_TOPIC, MID360_IMU_POSITION,
    MID360_LIDAR_IN_IMU, MID360_LIDAR_QUAT, MID360_LIDAR_ROTATION, MID360_MOUNT_POSITION,
    POINT_TOPIC, READY_TOPIC, SENSOR_POSITION,
)


def localization(bringup, output, slam, mid360=False):
    livo = slam != 'fast-lio'
    name = 'fastlivo2' if livo else 'fastlio'
    config = yaml.safe_load((bringup / f'config/{name}_sim.yaml').read_text())
    parameters = config['/**']['ros__parameters']
    parameters['common'].update(lid_topic=POINT_TOPIC, imu_topic=IMU_TOPIC)
    if livo:
        parameters['common']['img_topic'] = CAMERA_TOPIC
        if mid360:
            optical_from_head = np.array(HEAD_TO_CAMERA_OPTICAL)
            lidar_to_head = np.array(MID360_LIDAR_ROTATION).reshape(3, 3)
            lidar_in_camera = optical_from_head @ (np.array(MID360_MOUNT_POSITION) - HEAD_CAMERA_POSITION)
            parameters['common']['legbot_mid360_sim'] = True
            parameters['extrin_calib'].update(
                extrinsic_T=list(MID360_LIDAR_IN_IMU),
                extrinsic_R=list(MID360_LIDAR_ROTATION),
                Rcl=(optical_from_head @ lidar_to_head).ravel().tolist(), Pcl=lidar_in_camera.tolist())
            parameters['preprocess'].update(lidar_type=1, scan_line=4)
        else:
            dx, dy, dz = (camera - sensor for camera, sensor in zip(CAMERA_POSITION, SENSOR_POSITION))
            parameters['extrin_calib'].update(extrinsic_T=[0.0, 0.0, 0.0], Pcl=[dy, dz, -dx])
            # Include the same-tick Gazebo snapshot in the image's strict interval.
            parameters['time_offset']['img_time_offset'] = 0.001
        # Retain the stationary calibration during simulated foot strikes.
        parameters['imu'].update(ba_bg_est_en=False, gravity_est_en=False)
    else:
        parameters['common']['body_frame'] = IMU_FRAME
        parameters['mapping'].update(extrinsic_T=[0.0, 0.0, 0.0], det_range=25.0)
        parameters['publish']['path_en'] = False
        if mid360:
            parameters['preprocess'].update(lidar_type=1, scan_line=4, timestamp_unit=3)
            parameters['mapping'].update(extrinsic_T=list(MID360_LIDAR_IN_IMU),
                                         extrinsic_R=list(MID360_LIDAR_ROTATION), det_range=70.0)
    path = output / f'{name}.yaml'
    path.write_text(yaml.safe_dump(config))
    arguments = {'use_sim_time': 'true', 'config': str(path),
                 'sensor_frame': IMU_FRAME, 'lidar_frame': LIDAR_FRAME}
    if livo:
        arguments['path_topic'] = '/fast_lio/path'
        if mid360:
            camera_config = yaml.safe_load((bringup / 'config/fastlivo2_sim_camera.yaml').read_text())
            focal = HEAD_CAMERA_HEIGHT / (2 * math.tan(math.radians(HEAD_CAMERA_FOVY / 2)))
            camera_config['/**']['ros__parameters'].update(
                cam_width=HEAD_CAMERA_WIDTH, cam_height=HEAD_CAMERA_HEIGHT, cam_fx=focal, cam_fy=focal,
                cam_cx=HEAD_CAMERA_WIDTH / 2, cam_cy=HEAD_CAMERA_HEIGHT / 2)
            camera_path = output / 'fastlivo2_camera.yaml'
            camera_path.write_text(yaml.safe_dump(camera_config))
            arguments['camera_config'] = str(camera_path)
    if mid360:
        arguments['moving_mount'] = 'true'
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup / f'launch/{name}.launch.py')),
        launch_arguments=arguments.items())


def setup(context):
    output = Path('/logs')
    bringup = Path(get_package_share_directory('legbot_bringup'))
    scan = LaunchConfiguration('scan').perform(context) == 'true'
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    web = LaunchConfiguration('web').perform(context) == 'true'
    slam = LaunchConfiguration('slam').perform(context)
    mujoco = LaunchConfiguration('backend').perform(context) == 'mujoco'
    scene = LaunchConfiguration('mujoco_scene').perform(context)
    mid360 = LaunchConfiguration('lidar').perform(context) == 'mid360'
    flat_navigation = mujoco and scene in ('cylinders', 'room')
    scan = scan or web
    livo_camera = slam == 'fast-livo2-livo'
    if mujoco and livo_camera and not mid360:
        raise ValueError('RP1 MuJoCo FAST-LIVO2 requires the MID-360 sensor model')
    if mid360 and not mujoco:
        raise ValueError('The MID-360 sensor model requires the MuJoCo backend')
    max_speed = LaunchConfiguration('mujoco_max_speed').perform(context) if mujoco else '0.35'
    if not 0 < float(max_speed) <= 0.60:
        raise ValueError('mujoco_max_speed must be greater than 0 and at most 0.60 m/s')
    simulator = ['/usr/bin/python3', '/demo/simulation.py', '/rp1', '/motion.npz', '/logs', '--localize']
    if mujoco:
        simulator = ['/usr/bin/python3', '/demo/mujoco_sim.py', '/rp1-description/mjcf/robot_24dof.xml',
                     '/rp1', '--localize', '--scene', f'/demo/scenes/{scene}.xml']
        if mid360:
            simulator.extend(['--mid360-table', '/mujoco/mid360.npy'])
        if web or livo_camera:
            simulator.append('--camera')
    if gui:
        simulator.append('--gui')
    bridge_arguments = [
        '/world/rp1_flat/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        POINT_TOPIC + '@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        IMU_TOPIC + '@sensor_msgs/msg/Imu[gz.msgs.IMU',
    ]
    if livo_camera and not mujoco:
        simulator.append('--camera')
        bridge_arguments.append(CAMERA_TOPIC + '@sensor_msgs/msg/Image[gz.msgs.Image')
    lidar_transform = []
    if mid360:
        x, y, z = map(str, MID360_LIDAR_IN_IMU)
        qw, qx, qy, qz = map(str, MID360_LIDAR_QUAT)
        lidar_transform = ['--x', x, '--y', y, '--z', z,
                           '--qx', qx, '--qy', qy, '--qz', qz, '--qw', qw]
    actions = [
        ExecuteProcess(cmd=simulator, output='screen', on_exit=Shutdown(reason='RP1 simulation ended')),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=[*lidar_transform, '--frame-id', IMU_FRAME, '--child-frame-id', LIDAR_FRAME]),
    ]
    if not mid360:
        x, y, z = map(str, SENSOR_POSITION)
        actions.append(Node(package='tf2_ros', executable='static_transform_publisher', arguments=[
            '--x', x, '--y', y, '--z', z, '--frame-id', 'base', '--child-frame-id', IMU_FRAME]))
    if not mujoco:
        actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=bridge_arguments,
                            remappings=[('/world/rp1_flat/clock', '/clock')], output='screen'))
    mapping = localization(bringup, output, slam, mid360)
    if livo_camera:
        # Do not include the robot's initial contact and settling in IMU calibration.
        actions.extend([SetUseSimTime(True), ROSTimer(period=3.0, actions=[mapping])])
    else:
        actions.append(mapping)
    if livo_camera:
        camera_position = (np.array(HEAD_CAMERA_POSITION) - MID360_IMU_POSITION if mid360
                           else CAMERA_POSITION)
        cx, cy, cz = map(str, camera_position)
        actions.append(Node(package='tf2_ros', executable='static_transform_publisher', arguments=[
            '--x', cx, '--y', cy, '--z', cz, '--roll', '-1.57079632679', '--yaw', '-1.57079632679',
            '--frame-id', IMU_FRAME if mid360 else 'base', '--child-frame-id', CAMERA_FRAME]))
    if scan:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch/scan.launch.py')),
            launch_arguments={
                'use_sim_time': 'true', 'cmd_vel_topic': COMMAND_TOPIC,
                'shutdown_on_planner_exit': 'true',
                'max_vel': max_speed, 'max_vy': '0.22',
                'max_vyaw': '0.28' if flat_navigation else ('0.0' if mujoco else '0.50'),
                'kp_yaw': '0.65' if flat_navigation else '1.20',
                'min_walk_speed': '0.16',
                'min_approach_speed': '0.20' if mujoco else '0.16',
                'finish_dist': '0.40' if mujoco else '0.33', 'goal_slowdown_distance': '0.70',
                'cmd_accel_limit': '0.40', 'cmd_yaw_accel_limit': '0.35' if flat_navigation else '1.0',
                'stop_to_turn': 'false' if mujoco else 'true',
                'min_turn_speed_scale': '0.65' if flat_navigation else ('1.0' if mujoco else '0.30'),
                # Give RP1's swinging arms room around furniture and columns.
                'robot_radius': '0.48' if flat_navigation else '0.30', 'robot_half_length': '0.12',
                'planning_horizon': '4.5' if flat_navigation else '3.0',
                'inflation_z_up': '0.25', 'inflation_z_down': '0.65',
                'lidar_horizontal_fov_deg': '360.0', 'lidar_clear_outside_fov': 'false',
                'manual_goal_visual_standing_height': '0.75',
            }.items()))
    if web:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch/web_console.launch.py')),
            launch_arguments={'bind': '0.0.0.0', 'robot_label': 'RP1', 'slam': slam,
                              'robot_urdf': '/rp1-description/urdf/rp1_24dof.urdf' if mujoco else '',
                              'goal_topic': '/scan/goal', 'ready_topic': READY_TOPIC,
                              'camera_topic': CAMERA_TOPIC,
                              'camera_enabled': str(mujoco or livo_camera).lower(),
                              'head_enabled': str(mujoco).lower(),
                              'rp1_motion_diagnostics': str(mujoco).lower(),
                              'manual_cmd_topic': MANUAL_COMMAND_TOPIC if mujoco else ''}.items()))
    if gui and not mujoco:
        rviz = output / 'rp1.rviz'
        config = yaml.safe_load(Path('/g1/fastlio.rviz').read_text())
        manager = config['Visualization Manager']
        if slam == 'fast-lio':
            manager['Displays'] = [display for display in manager['Displays']
                                   if display['Class'] != 'rviz_default_plugins/Path']
        if scan:
            manager['Tools'].append({'Class': 'rviz_default_plugins/SetGoal',
                                     'Topic': {'Value': '/scan/goal'}})
            for name, topic in [('SCAN path', '/local_planner/optimal_path'),
                                ('SCAN goal', '/scan/manual_ground_goal')]:
                manager['Displays'].append({'Class': 'rviz_default_plugins/Marker', 'Name': name,
                                            'Enabled': True, 'Topic': {'Value': topic}})
        rviz.write_text(yaml.safe_dump(config))
        actions.append(Node(package='rviz2', executable='rviz2', arguments=['-d', str(rviz)],
                            parameters=[{'use_sim_time': True}], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scan', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('web', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('backend', default_value='gazebo', choices=['gazebo', 'mujoco']),
        DeclareLaunchArgument('mujoco_scene', default_value='terrain',
                              choices=['terrain', 'cylinders', 'room']),
        DeclareLaunchArgument('lidar', default_value='ideal', choices=['ideal', 'mid360']),
        DeclareLaunchArgument('mujoco_max_speed', default_value='0.35'),
        DeclareLaunchArgument('slam', default_value='fast-lio',
                              choices=['fast-lio', 'fast-livo2-livo']),
        OpaqueFunction(function=setup),
    ])
