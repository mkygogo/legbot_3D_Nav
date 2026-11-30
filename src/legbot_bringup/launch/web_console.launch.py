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
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='legbot_bringup', executable='web_console', output='screen',
            parameters=[{
                'bind': ParameterValue(LaunchConfiguration('bind'), value_type=str),
                'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
        ),
    ])
