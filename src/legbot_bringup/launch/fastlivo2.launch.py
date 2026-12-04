"""Launch the optional FAST-LIVO2 Jazzy overlay."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('legbot_bringup'), 'config')
    vision = LaunchConfiguration('vision')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('vision', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('publish_navigation', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('config', default_value=os.path.join(config, 'fastlivo2_sim.yaml')),
        DeclareLaunchArgument('camera_config', default_value=os.path.join(config, 'fastlivo2_sim_camera.yaml')),
        DeclareLaunchArgument('sensor_frame', default_value='livox_imu_link'),
        DeclareLaunchArgument('lidar_frame', default_value='livox_link'),
        DeclareLaunchArgument('moving_mount', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('path_topic', default_value='/path'),
        Node(package='fast_livo2', executable='fastlivo_mapping', name='fastlivo_mapping',
             output='screen', on_exit=Shutdown(reason='FAST-LIVO2 stopped'), parameters=[
                 LaunchConfiguration('config'),
                 LaunchConfiguration('camera_config'),
                 {'common.img_en': ParameterValue(vision, value_type=bool), 'use_sim_time': use_sim_time},
             ], remappings=[
                 ('/aft_mapped_to_init', '/fast_livo/odometry_sensor'),
                 ('/cloud_registered', '/fast_lio/cloud_registered'),
                 ('/path', LaunchConfiguration('path_topic')),
             ]),
        Node(package='legbot_bringup', executable='fastlio_odom_adapter', output='screen',
             condition=IfCondition(LaunchConfiguration('publish_navigation')),
             parameters=[{'use_sim_time': use_sim_time,
                          'sensor_frame': LaunchConfiguration('sensor_frame'),
                          'lidar_frame': LaunchConfiguration('lidar_frame'),
                          'moving_mount': ParameterValue(LaunchConfiguration('moving_mount'),
                                                         value_type=bool)}], remappings=[
                 ('input', '/fast_livo/odometry_sensor'),
                 ('output', '/fast_lio/odometry_base'),
                 ('lidar_output', '/fast_lio/odometry_lidar'),
             ]),
    ])
