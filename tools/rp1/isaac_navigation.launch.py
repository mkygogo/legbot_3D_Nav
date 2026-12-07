"""Launch the ROS 2 navigation stack for an externally running RP1 Isaac Sim."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml

from navigation import (COMMAND_TOPIC, IMU_FRAME, IMU_TOPIC, LIDAR_FRAME,
                        MID360_LIDAR_IN_IMU, POINT_TOPIC, READY_TOPIC)


def setup(context):
    bringup = Path(get_package_share_directory("legbot_bringup"))
    config = yaml.safe_load((bringup / "config/fastlio_sim.yaml").read_text())
    parameters = config["/**"]["ros__parameters"]
    parameters["common"].update(lid_topic=POINT_TOPIC, imu_topic=IMU_TOPIC, body_frame=IMU_FRAME)
    # The RTX rotary LiDAR and IMU both use the axes of the head.
    parameters["mapping"].update(extrinsic_T=list(MID360_LIDAR_IN_IMU), det_range=30.0)
    parameters["point_filter_num"] = 6
    lio_config = Path("/logs/fastlio_isaac.yaml")
    lio_config.write_text(yaml.safe_dump(config))

    def include(launch_file, **arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / "launch" / launch_file)),
            launch_arguments=arguments.items(),
        )

    return [
        include("fastlio.launch.py", use_sim_time="true", config=str(lio_config),
                moving_mount="true", sensor_frame=IMU_FRAME, lidar_frame=LIDAR_FRAME),
        include("scan.launch.py", use_sim_time="true", cmd_vel_topic=COMMAND_TOPIC,
                shutdown_on_planner_exit="true", max_vel="0.35", max_vy="0.20", max_vyaw="0.50",
                lidar_horizontal_fov_deg="360.0", lidar_clear_outside_fov="false",
                robot_radius="0.30", robot_half_length="0.12", min_walk_speed="0.24",
                min_approach_speed="0.24", finish_dist="0.33",
                inflation_z_up="0.25", inflation_z_down="0.65"),
        include("web_console.launch.py",
                bind=LaunchConfiguration("bind").perform(context),
                port=LaunchConfiguration("port").perform(context),
                robot_label="RP1", goal_topic="/scan/goal", ready_topic=READY_TOPIC,
                camera_enabled="false", rp1_motion_diagnostics="true"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("bind", default_value="127.0.0.1"),
        DeclareLaunchArgument("port", default_value="18780"),
        OpaqueFunction(function=setup),
    ])
