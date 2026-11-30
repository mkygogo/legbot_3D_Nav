"""Run the pinned G1 Gazebo model with the Legbot localization pipeline."""

import os
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, Shutdown, TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


SENSOR_POSITION = (0.20, 0.0, 0.52)
SENSOR_FRAME = 'g1_lidar'
CAMERA_POSITION = (0.26, 0.0, 0.54)
CAMERA_FRAME = 'g1_front_camera_optical'
CAMERA_TOPIC = '/g1/front_camera/image'
SCAN_TOPIC = '/g1/lidar/scan'
POINT_TOPIC = SCAN_TOPIC + '/points'
IMU_TOPIC = '/g1/lidar/imu'


def prepare_model(sim, output, building, imu_frame, vision):
    model = ET.parse(sim / 'models/g1_29dof_training_pd/model.sdf')
    if building:
        # Hold the policy's nominal stance while the larger scene and sensors start.
        policy = Path(get_package_share_directory('g1_locomotion'))
        robot = yaml.safe_load((policy / 'config/robot.yaml').read_text())
        positions = robot['robot']['default_positions']
        for controller in model.findall(
                "./model/plugin[@name='gz::sim::systems::JointPositionController']"):
            position = controller.find('initial_position')
            if position is None:
                position = ET.SubElement(controller, 'initial_position')
            position.text = str(positions[controller.findtext('joint_name')])
    pelvis = model.find("./model/link[@name='pelvis']")
    # A rigid test mount above and in front of the pelvis isolates the SLAM test
    # from the articulated waist. The dedicated IMU is co-located with the LiDAR.
    pose = ' '.join(map(str, (*SENSOR_POSITION, 0, 0, 0)))
    pelvis.extend(ET.fromstring(f'''
    <sensors>
      <sensor name="fastlio_lidar" type="gpu_lidar">
        <pose>{pose}</pose><gz_frame_id>{SENSOR_FRAME}</gz_frame_id>
        <topic>{SCAN_TOPIC}</topic><always_on>true</always_on><update_rate>10</update_rate>
        <lidar>
          <scan>
            <horizontal><samples>720</samples><resolution>1</resolution>
              <min_angle>-3.141592654</min_angle><max_angle>3.141592654</max_angle>
            </horizontal>
            <vertical><samples>32</samples><resolution>1</resolution>
              <min_angle>-0.35</min_angle><max_angle>0.52</max_angle>
            </vertical>
          </scan>
          <range><min>0.1</min><max>25</max><resolution>0.01</resolution></range>
        </lidar>
      </sensor>
      <sensor name="fastlio_imu" type="imu">
        <pose>{pose}</pose><gz_frame_id>{imu_frame}</gz_frame_id>
        <topic>{IMU_TOPIC}</topic><always_on>true</always_on><update_rate>200</update_rate>
      </sensor>
    </sensors>
    '''))
    if vision:
        camera_pose = ' '.join(map(str, (*CAMERA_POSITION, 0, 0, 0)))
        # Match the intrinsics in fastlivo2_sim_camera.yaml.
        pelvis.append(ET.fromstring(f'''
        <sensor name="front_camera" type="camera">
          <pose>{camera_pose}</pose><gz_frame_id>{CAMERA_FRAME}</gz_frame_id>
          <topic>{CAMERA_TOPIC}</topic><always_on>true</always_on><update_rate>10</update_rate>
          <camera>
            <horizontal_fov>2.094</horizontal_fov>
            <image><width>640</width><height>360</height><format>R8G8B8</format></image>
            <clip><near>0.1</near><far>25</far></clip>
          </camera>
        </sensor>
        '''))
    model_path = output / 'g1-fastlio.sdf'
    model.write(model_path)
    return model_path


def add_flat_landmarks(scene):
    # Use landmarks outside the walking lane, providing planes along all three axes.
    for name, pose, size in [
        ('side_wall', '2 3 1.4 0 0 0', '10 0.2 2.8'),
        ('end_wall', '7 0 1.4 0 0 0', '0.2 6 2.8'),
        ('rear_wall', '-3 0 1.4 0 0 0', '0.2 6 2.8'),
        ('column', '1.8 -2 1.2 0 0 0.35', '0.8 1 2.4'),
    ]:
        scene.append(ET.fromstring(f'''
        <model name="{name}">
          <static>true</static><pose>{pose}</pose>
          <link name="body">
            <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
            <visual name="visual"><geometry><box><size>{size}</size></box></geometry></visual>
          </link>
        </model>'''))


def prepare_world(sim, bringup, output, building):
    source = bringup / 'worlds/Building.sdf' if building else sim / 'worlds/empty_world.sdf'
    world = ET.parse(source)
    scene = world.find('./world')
    if building:
        if scene.find("./plugin[@name='gz::sim::systems::Imu']") is None:
            ET.SubElement(scene, 'plugin', filename='gz-sim-imu-system', name='gz::sim::systems::Imu')
    else:
        add_flat_landmarks(scene)
    path = output / 'g1-fastlio-world.sdf'
    world.write(path)
    return path, scene.attrib['name']


def prepare_localization(bringup, output, slam, imu_frame):
    livo = slam != 'fast-lio'
    name = 'fastlivo2' if livo else 'fastlio'
    config = yaml.safe_load((bringup / f'config/{name}_sim.yaml').read_text())
    parameters = config['/**']['ros__parameters']
    parameters['common'].update(lid_topic=POINT_TOPIC, imu_topic=IMU_TOPIC)
    if livo:
        dx, dy, dz = (camera - lidar for camera, lidar in zip(CAMERA_POSITION, SENSOR_POSITION))
        # The shared Rcl maps body axes to optical axes: (-y, -z, x).
        parameters['common']['img_topic'] = CAMERA_TOPIC
        parameters['extrin_calib'].update(extrinsic_T=[0.0, 0.0, 0.0], Pcl=[dy, dz, -dx])
    else:
        parameters['common']['body_frame'] = imu_frame
        parameters['mapping'].update(extrinsic_T=[0.0, 0.0, 0.0], det_range=25.0)
    config_path = output / f'{name}.yaml'
    config_path.write_text(yaml.safe_dump(config))
    arguments = {'use_sim_time': 'true', 'config': str(config_path),
                 'sensor_frame': imu_frame, 'lidar_frame': SENSOR_FRAME}
    if livo:
        arguments['vision'] = str(slam == 'fast-livo2-livo').lower()
        arguments['path_topic'] = '/fast_lio/path'
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup / f'launch/{name}.launch.py')),
        launch_arguments=arguments.items())


def setup(context):
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    scan = LaunchConfiguration('scan').perform(context) == 'true'
    web = LaunchConfiguration('web').perform(context) == 'true'
    slam = LaunchConfiguration('slam').perform(context)
    vision = slam == 'fast-livo2-livo'
    # The Gazebo FAST-LIVO2 overlay reports this child frame in its raw odometry.
    imu_frame = 'g1_lidar_imu' if slam == 'fast-lio' else 'livox_imu_link'
    if web and not scan:
        raise RuntimeError('G1 web navigation requires scan:=true')
    building = LaunchConfiguration('world').perform(context) == 'building'
    sim = Path(get_package_share_directory('g1_sim'))
    bringup = Path(get_package_share_directory('legbot_bringup'))
    output = Path(os.environ['ROS_LOG_DIR'])
    model = prepare_model(sim, output, building, imu_frame, vision)
    world, world_name = prepare_world(sim, bringup, output, building)
    # Keep the GO2 arena's west-side starting point, with the G1 spawn height.
    spawn_x, spawn_y = (-27.0, 6.0) if building else (0.0, 0.0)

    bridge = yaml.safe_load((sim / 'bridges/g1_pos_bridge.yaml').read_text())
    inputs = [
        (POINT_TOPIC, 'sensor_msgs/msg/PointCloud2', 'gz.msgs.PointCloudPacked'),
        (IMU_TOPIC, 'sensor_msgs/msg/Imu', 'gz.msgs.IMU'),
    ]
    if vision:
        inputs.append((CAMERA_TOPIC, 'sensor_msgs/msg/Image', 'gz.msgs.Image'))
    for topic, ros_type, gz_type in inputs:
        bridge.append({'ros_topic_name': topic, 'gz_topic_name': topic,
                       'ros_type_name': ros_type, 'gz_type_name': gz_type, 'direction': 'GZ_TO_ROS'})
    bridge_path = output / 'bridge.yaml'
    bridge_path.write_text(yaml.safe_dump(bridge))

    gazebo_env = {'GZ_SIM_RESOURCE_PATH': os.pathsep.join(str(path) for path in
                  (sim / 'models', bringup / 'models'))}
    x, y, z = map(str, SENSOR_POSITION)
    actions = [
        ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', str(world)],
                       additional_env=gazebo_env, output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': str(bridge_path)}], output='screen'),
        TimerAction(period=2.0, actions=[
            Node(package='ros_gz_sim', executable='create',
                 arguments=['-world', world_name, '-file', str(model), '-name', 'g1',
                            '-x', str(spawn_x), '-y', str(spawn_y), '-z', '0.80'],
                 output='screen'),
        ]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', x, '--y', y, '--z', z, '--frame-id', 'base', '--child-frame-id', imu_frame]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', imu_frame, '--child-frame-id', SENSOR_FRAME]),
        TimerAction(period=7.0 if vision else 5.0,
                    actions=[prepare_localization(bringup, output, slam, imu_frame)]),
    ]
    if vision:
        cx, cy, cz = map(str, CAMERA_POSITION)
        actions.append(Node(package='tf2_ros', executable='static_transform_publisher',
                            arguments=['--x', cx, '--y', cy, '--z', cz,
                                       '--roll', '-1.57079632679', '--yaw', '-1.57079632679',
                                       '--frame-id', 'base', '--child-frame-id', CAMERA_FRAME]))
    if building:
        actions.append(
            ExecuteProcess(cmd=['/usr/bin/python3', str(Path(__file__).with_name('policy_odometry.py'))],
                           on_exit=Shutdown(reason='G1 policy odometry filter exited'), output='screen'))
    if scan:
        actions.extend([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(bringup / 'launch/scan.launch.py')),
                launch_arguments={
                    'use_sim_time': 'true', 'cmd_vel_topic': '/g1/scan_cmd_vel',
                    'shutdown_on_planner_exit': 'true',
                    'max_vel': '0.40', 'max_vy': '0.25', 'max_vyaw': '0.55',
                    'stop_to_turn': 'false', 'min_turn_speed_scale': '0.70',
                    'min_walk_speed': '0.20',
                    'min_approach_speed': '0.20',
                    'cmd_accel_limit': '0.45', 'cmd_yaw_accel_limit': '1.0',
                    'finish_dist': '0.33', 'goal_slowdown_distance': '0.60',
                    'robot_radius': '0.30', 'robot_half_length': '0.12',
                    'inflation_z_up': '0.25', 'inflation_z_down': '0.65',
                    'lidar_horizontal_fov_deg': '360.0', 'lidar_clear_outside_fov': 'false',
                    'manual_goal_visual_standing_height': '0.63',
                }.items()),
            ExecuteProcess(cmd=['/usr/bin/python3', str(Path(__file__).with_name('scan_velocity.py'))],
                           on_exit=Shutdown(reason='G1 velocity guard exited'), output='screen'),
        ])
    if web:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch/web_console.launch.py')),
            launch_arguments={'bind': '0.0.0.0', 'robot_label': 'G1',
                              'goal_topic': '/scan/goal', 'ready_topic': '/g1/nav_ready',
                              'slam': slam, 'camera_topic': CAMERA_TOPIC,
                              'camera_enabled': str(vision).lower()}.items()))
    if gui:
        gz_gui = ['gz', 'sim', '-g']
        if building:
            # Retain Gazebo's standard GUI plugins and frame the west-side spawn.
            default_gui = (Path(get_package_prefix('gz_sim_vendor')) /
                           'opt/gz_sim_vendor/share/gz/gz-sim8/gui/gui.config')
            gui_path = output / 'gazebo.gui.config'
            gui_path.write_text(default_gui.read_text().replace(
                '<camera_pose>-6 0 6 0 0.5 0</camera_pose>',
                f'<camera_pose>{spawn_x - 5} {spawn_y} 4 0 0.5 0</camera_pose>', 1))
            gz_gui.extend(['--gui-config', str(gui_path)])
        rviz_path = Path(__file__).with_name('fastlio.rviz')
        if scan:
            rviz = yaml.safe_load(rviz_path.read_text())
            manager = rviz['Visualization Manager']
            manager['Tools'].append({'Class': 'rviz_default_plugins/SetGoal',
                                     'Topic': {'Value': '/scan/goal'}})
            for name, topic in [('SCAN path', '/local_planner/optimal_path'),
                                ('SCAN goal', '/scan/manual_ground_goal')]:
                manager['Displays'].append({'Class': 'rviz_default_plugins/Marker',
                                            'Name': name, 'Enabled': True,
                                            'Topic': {'Value': topic}})
            rviz_path = output / 'g1-scan.rviz'
            rviz_path.write_text(yaml.safe_dump(rviz))
        actions.extend([
            ExecuteProcess(cmd=gz_gui, additional_env=gazebo_env, output='screen'),
            Node(package='rviz2', executable='rviz2',
                 arguments=['-d', str(rviz_path)],
                 parameters=[{'use_sim_time': True}], output='screen'),
        ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('scan', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('web', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('world', default_value='flat', choices=['flat', 'building']),
        DeclareLaunchArgument('slam', default_value='fast-lio',
                              choices=['fast-lio', 'fast-livo2-lio', 'fast-livo2-livo']),
        OpaqueFunction(function=setup),
    ])
