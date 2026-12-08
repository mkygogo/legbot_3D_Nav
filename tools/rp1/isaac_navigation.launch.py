"""Launch the ROS 2 navigation stack for an externally running RP1 Isaac Sim."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml

from navigation import (CAMERA_TOPIC, COMMAND_TOPIC, IMU_FRAME, IMU_TOPIC, ISAAC_LIDAR_POSITION,
                        LIDAR_FRAME, MANUAL_COMMAND_TOPIC, MID360_IMU_POSITION, POINT_TOPIC, READY_TOPIC)


def setup(context):
    bringup = Path(get_package_share_directory("legbot_bringup"))
    config = yaml.safe_load((bringup / "config/fastlio_sim.yaml").read_text())
    parameters = config["/**"]["ros__parameters"]
    parameters["common"].update(lid_topic=POINT_TOPIC, imu_topic=IMU_TOPIC, body_frame=IMU_FRAME)
    # The RTX rotary LiDAR and IMU both use the axes of the head.
    lidar_in_imu = [lidar - imu for lidar, imu in zip(ISAAC_LIDAR_POSITION, MID360_IMU_POSITION)]
    parameters["mapping"].update(extrinsic_T=lidar_in_imu, det_range=30.0)
    parameters["point_filter_num"] = 6
    lio_config = Path("/logs/fastlio_isaac.yaml")
    lio_config.write_text(yaml.safe_dump(config))
    max_speed = LaunchConfiguration("max_speed").perform(context)
    if not 0 < float(max_speed) <= 0.60:
        raise ValueError("max_speed must be greater than 0 and at most 0.60 m/s")
    scene = LaunchConfiguration("scene").perform(context)
    local_flat_scene = scene in ("room", "cylinders")

    def include(launch_file, **arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / "launch" / launch_file)),
            launch_arguments=arguments.items(),
        )

    return [
        include("fastlio.launch.py", use_sim_time="true", config=str(lio_config),
                moving_mount="true", sensor_frame=IMU_FRAME, lidar_frame=LIDAR_FRAME),
        include("scan.launch.py", use_sim_time="true", cmd_vel_topic=COMMAND_TOPIC,
                shutdown_on_planner_exit="true", max_vel=max_speed, max_vy="0.20",
                max_vyaw="0.0" if scene == "terrain" else "0.28" if local_flat_scene else "0.50",
                lidar_horizontal_fov_deg="360.0", lidar_clear_outside_fov="false",
                robot_radius="0.48" if local_flat_scene else "0.30",
                robot_half_length="0.12", min_walk_speed="0.24",
                min_approach_speed="0.24", finish_dist="0.33",
                stop_to_turn="false" if local_flat_scene or scene == "terrain" else "true",
                inflation_z_up="0.25", inflation_z_down="0.65"),
        include("web_console.launch.py",
                bind=LaunchConfiguration("bind").perform(context),
                port=LaunchConfiguration("port").perform(context),
                robot_label="RP1", goal_topic="/scan/goal", ready_topic=READY_TOPIC,
                camera_topic=CAMERA_TOPIC, camera_enabled="true", head_enabled="true",
                manual_cmd_topic=MANUAL_COMMAND_TOPIC, rp1_motion_diagnostics="true"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("bind", default_value="127.0.0.1"),
        DeclareLaunchArgument("port", default_value="18780"),
        DeclareLaunchArgument("max_speed", default_value="0.35"),
        DeclareLaunchArgument("scene", default_value="warehouse"),
        OpaqueFunction(function=setup),
    ])
