"""Serve the browser navigation console alongside an existing simulation."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bind', default_value='127.0.0.1'),
        DeclareLaunchArgument('port', default_value='8765'),
        DeclareLaunchArgument('slam', default_value='fast-lio',
                              choices=['fast-lio', 'fast-livo2-lio', 'fast-livo2-livo']),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('goal_topic', default_value='/scan/waypoint_input'),
        DeclareLaunchArgument('ready_topic', default_value='/go2/demo_ready'),
        DeclareLaunchArgument('camera_enabled', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera_topic', default_value='/go2/front_camera/image'),
        DeclareLaunchArgument('head_enabled', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rp1_motion_diagnostics', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('manual_cmd_topic', default_value=''),
        DeclareLaunchArgument('robot_label', default_value=''),
        DeclareLaunchArgument('robot_urdf', default_value=''),
        DeclareLaunchArgument('speed_limit_topic', default_value=''),
        DeclareLaunchArgument('navigation_speed', default_value='0.35'),
        Node(
            package='legbot_bringup', executable='web_console', output='screen',
            parameters=[{
                'bind': ParameterValue(LaunchConfiguration('bind'), value_type=str),
                'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                'slam': ParameterValue(LaunchConfiguration('slam'), value_type=str),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'camera_enabled': ParameterValue(LaunchConfiguration('camera_enabled'), value_type=bool),
                'head_enabled': ParameterValue(LaunchConfiguration('head_enabled'), value_type=bool),
                'rp1_motion_diagnostics': ParameterValue(
                    LaunchConfiguration('rp1_motion_diagnostics'), value_type=bool),
                'manual_cmd_topic': ParameterValue(LaunchConfiguration('manual_cmd_topic'), value_type=str),
                'robot_label': ParameterValue(LaunchConfiguration('robot_label'), value_type=str),
                'robot_urdf': ParameterValue(LaunchConfiguration('robot_urdf'), value_type=str),
                'speed_limit_topic': ParameterValue(LaunchConfiguration('speed_limit_topic'), value_type=str),
                'navigation_speed': ParameterValue(LaunchConfiguration('navigation_speed'), value_type=float),
            }],
            remappings=[('/scan/waypoint_input', LaunchConfiguration('goal_topic')),
                        ('/go2/demo_ready', LaunchConfiguration('ready_topic')),
                        ('/go2/front_camera/image', LaunchConfiguration('camera_topic'))],
        ),
    ])
