"""Launch the ROS 2 navigation stack for an externally running RP1 Isaac Sim."""

from pathlib import Path
import math

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ROSTimer, SetUseSimTime
import yaml

from navigation import (CAMERA_TOPIC, COMMAND_TOPIC, HEAD_CAMERA_FOVY, HEAD_CAMERA_HEIGHT,
                        HEAD_CAMERA_POSITION, HEAD_CAMERA_WIDTH, HEAD_TO_CAMERA_OPTICAL,
                        IMU_FRAME, IMU_TOPIC, ISAAC_LIDAR_POSITION, LIDAR_FRAME, MANUAL_COMMAND_TOPIC,
                        MID360_IMU_POSITION, POINT_TOPIC, READY_TOPIC)


def write_slam_config(bringup, slam):
    livo = slam == "fast-livo2-livo"
    name = "fastlivo2" if livo else "fastlio"
    config = yaml.safe_load((bringup / f"config/{name}_sim.yaml").read_text())
    parameters = config["/**"]["ros__parameters"]
    parameters["common"].update(lid_topic=POINT_TOPIC, imu_topic=IMU_TOPIC)
    lidar_in_imu = [lidar - imu for lidar, imu in zip(ISAAC_LIDAR_POSITION, MID360_IMU_POSITION)]
    path = Path(f"/logs/{name}_isaac.yaml")
    arguments = {"config": str(path), "use_sim_time": "true", "moving_mount": "true",
                 "sensor_frame": IMU_FRAME, "lidar_frame": LIDAR_FRAME}

    if livo:
        # The RP1 adapter uses measurement timestamps and publishes the head IMU twist.
        # Type 8 consumes the RTX XYZI cloud already expressed at the publication pose.
        parameters["common"].update(img_topic=CAMERA_TOPIC, legbot_mid360_sim=True)
        camera_to_lidar = [lidar - camera for lidar, camera in zip(ISAAC_LIDAR_POSITION, HEAD_CAMERA_POSITION)]
        optical_rotation = HEAD_TO_CAMERA_OPTICAL
        parameters["extrin_calib"].update(
            extrinsic_T=lidar_in_imu,
            Rcl=[value for row in optical_rotation for value in row],
            Pcl=[sum(a * b for a, b in zip(row, camera_to_lidar)) for row in optical_rotation])
        # The mapper uses an exclusive upper bound when cutting points at the image time.
        parameters["time_offset"]["img_time_offset"] = 0.001
        parameters["preprocess"].update(lidar_type=8, point_filter_num=4)
        parameters["imu"].update(ba_bg_est_en=False, gravity_est_en=False)
        camera = yaml.safe_load((bringup / "config/fastlivo2_sim_camera.yaml").read_text())
        focal = HEAD_CAMERA_HEIGHT / (2 * math.tan(math.radians(HEAD_CAMERA_FOVY / 2)))
        camera["/**"]["ros__parameters"].update(
            cam_width=HEAD_CAMERA_WIDTH, cam_height=HEAD_CAMERA_HEIGHT, cam_fx=focal, cam_fy=focal,
            cam_cx=HEAD_CAMERA_WIDTH / 2, cam_cy=HEAD_CAMERA_HEIGHT / 2)
        camera_path = Path("/logs/fastlivo2_isaac_camera.yaml")
        camera_path.write_text(yaml.safe_dump(camera))
        arguments.update(camera_config=str(camera_path), path_topic="/fast_lio/path")
    else:
        parameters["common"]["body_frame"] = IMU_FRAME
        parameters["mapping"].update(extrinsic_T=lidar_in_imu, det_range=30.0)
        parameters["point_filter_num"] = 6
    path.write_text(yaml.safe_dump(config))
    return f"{name}.launch.py", arguments


def setup(context):
    bringup = Path(get_package_share_directory("legbot_bringup"))
    slam = LaunchConfiguration("slam").perform(context)
    slam_launch, slam_arguments = write_slam_config(bringup, slam)
    max_speed = LaunchConfiguration("max_speed").perform(context)
    if not 0 < float(max_speed) <= 0.60:
        raise ValueError("max_speed must be greater than 0 and at most 0.60 m/s")
    scene = LaunchConfiguration("scene").perform(context)
    local_flat_scene = scene in ("room", "cylinders")
    speed_limit_topic = "/rp1/navigation_speed_limit"

    def include(launch_file, **arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / "launch" / launch_file)),
            launch_arguments=arguments.items(),
        )

    mapping = include(slam_launch, **slam_arguments)
    # Let the biped settle before the visual-inertial mapper initializes gravity.
    startup = ([SetUseSimTime(True), ROSTimer(period=3.0, actions=[mapping])]
               if slam == "fast-livo2-livo" else [mapping])
    return [
        *startup,
        include("scan.launch.py", use_sim_time="true", cmd_vel_topic=COMMAND_TOPIC,
                shutdown_on_planner_exit="true", max_vel=max_speed, max_vy="0.20",
                speed_limit_topic=speed_limit_topic,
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
                robot_label="RP1", goal_topic="/scan/goal", ready_topic=READY_TOPIC, slam=slam,
                speed_limit_topic=speed_limit_topic, navigation_speed=max_speed,
                robot_urdf="/rp1-description/urdf/rp1_24dof.urdf",
                camera_topic=CAMERA_TOPIC, camera_enabled="true", head_enabled="true",
                manual_cmd_topic=MANUAL_COMMAND_TOPIC, rp1_motion_diagnostics="true"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("bind", default_value="127.0.0.1"),
        DeclareLaunchArgument("port", default_value="18780"),
        DeclareLaunchArgument("max_speed", default_value="0.35"),
        DeclareLaunchArgument("scene", default_value="warehouse"),
        DeclareLaunchArgument("slam", default_value="fast-lio", choices=["fast-lio", "fast-livo2-livo"]),
        OpaqueFunction(function=setup),
    ])
