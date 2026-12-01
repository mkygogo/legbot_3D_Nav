"""Run RP1 with SLAM, optional SCAN navigation, and the Web console."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, Shutdown,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, ROSTimer, SetUseSimTime
import yaml

from navigation import (
    CAMERA_FRAME, CAMERA_POSITION, CAMERA_TOPIC, COMMAND_TOPIC, IMU_FRAME, IMU_TOPIC,
    LIDAR_FRAME, POINT_TOPIC, READY_TOPIC, SENSOR_POSITION,
)


def localization(bringup, output, slam):
    livo = slam != 'fast-lio'
    name = 'fastlivo2' if livo else 'fastlio'
    config = yaml.safe_load((bringup / f'config/{name}_sim.yaml').read_text())
    parameters = config['/**']['ros__parameters']
    parameters['common'].update(lid_topic=POINT_TOPIC, imu_topic=IMU_TOPIC)
    if livo:
        dx, dy, dz = (camera - sensor for camera, sensor in zip(CAMERA_POSITION, SENSOR_POSITION))
        # Rcl maps the LiDAR's forward/left/up axes to optical right/down/forward.
        parameters['common']['img_topic'] = CAMERA_TOPIC
        parameters['extrin_calib'].update(extrinsic_T=[0.0, 0.0, 0.0], Pcl=[dy, dz, -dx])
        # Gazebo stamps both snapshots on the same tick. FAST-LIVO2 uses a
        # strict interval end, so include the matching LiDAR scan in this image's update.
        parameters['time_offset']['img_time_offset'] = 0.001
        # Gazebo IMU has no injected bias or noise. Retain the stationary
        # calibration instead of fitting new bias and gravity during foot strikes.
        parameters['imu'].update(ba_bg_est_en=False, gravity_est_en=False)
    else:
        parameters['common']['body_frame'] = IMU_FRAME
        parameters['mapping'].update(extrinsic_T=[0.0, 0.0, 0.0], det_range=25.0)
        parameters['publish']['path_en'] = False
    path = output / f'{name}.yaml'
    path.write_text(yaml.safe_dump(config))
    arguments = {'use_sim_time': 'true', 'config': str(path),
                 'sensor_frame': IMU_FRAME, 'lidar_frame': LIDAR_FRAME}
    if livo:
        arguments['path_topic'] = '/fast_lio/path'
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
    scan = scan or web
    camera = slam == 'fast-livo2-livo'
    simulator = ['/usr/bin/python3', '/demo/simulation.py', '/rp1', '/motion.npz', '/logs', '--localize']
    if gui:
        simulator.append('--gui')
    bridge_arguments = [
        '/world/rp1_flat/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        POINT_TOPIC + '@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        IMU_TOPIC + '@sensor_msgs/msg/Imu[gz.msgs.IMU',
    ]
    if camera:
        simulator.append('--camera')
        bridge_arguments.append(CAMERA_TOPIC + '@sensor_msgs/msg/Image[gz.msgs.Image')
    actions = [
        ExecuteProcess(cmd=simulator, output='screen', on_exit=Shutdown(reason='RP1 simulation ended')),
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=bridge_arguments,
             remappings=[('/world/rp1_flat/clock', '/clock')], output='screen'),
        Node(package='tf2_ros', executable='static_transform_publisher', arguments=[
            '--x', str(SENSOR_POSITION[0]), '--y', str(SENSOR_POSITION[1]), '--z', str(SENSOR_POSITION[2]),
            '--frame-id', 'base', '--child-frame-id', IMU_FRAME]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', IMU_FRAME, '--child-frame-id', LIDAR_FRAME]),
    ]
    mapping = localization(bringup, output, slam)
    if camera:
        # Do not include the robot's initial contact and settling in IMU calibration.
        actions.extend([SetUseSimTime(True), ROSTimer(period=3.0, actions=[mapping])])
    else:
        actions.append(mapping)
    if camera:
        cx, cy, cz = map(str, CAMERA_POSITION)
        actions.append(Node(package='tf2_ros', executable='static_transform_publisher', arguments=[
            '--x', cx, '--y', cy, '--z', cz, '--roll', '-1.57079632679', '--yaw', '-1.57079632679',
            '--frame-id', 'base', '--child-frame-id', CAMERA_FRAME]))
    if scan:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch/scan.launch.py')),
            launch_arguments={
                'use_sim_time': 'true', 'cmd_vel_topic': COMMAND_TOPIC,
                'shutdown_on_planner_exit': 'true',
                'max_vel': '0.35', 'max_vy': '0.22', 'max_vyaw': '0.50',
                'min_walk_speed': '0.16', 'min_approach_speed': '0.16',
                'finish_dist': '0.33', 'goal_slowdown_distance': '0.70',
                'cmd_accel_limit': '0.40', 'cmd_yaw_accel_limit': '1.0',
                'robot_radius': '0.30', 'robot_half_length': '0.12',
                'inflation_z_up': '0.25', 'inflation_z_down': '0.65',
                'lidar_horizontal_fov_deg': '360.0', 'lidar_clear_outside_fov': 'false',
                'manual_goal_visual_standing_height': '0.75',
            }.items()))
    if web:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch/web_console.launch.py')),
            launch_arguments={'bind': '0.0.0.0', 'robot_label': 'RP1', 'slam': slam,
                              'goal_topic': '/scan/goal', 'ready_topic': READY_TOPIC,
                              'camera_topic': CAMERA_TOPIC,
                              'camera_enabled': str(camera).lower()}.items()))
    if gui:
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
        DeclareLaunchArgument('slam', default_value='fast-lio',
                              choices=['fast-lio', 'fast-livo2-livo']),
        OpaqueFunction(function=setup),
    ])
