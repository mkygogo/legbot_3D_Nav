"""Run the RP1 walking policy and native RTX LiDAR in Isaac Sim 5.1."""

import argparse
import math
import time
from pathlib import Path
from tempfile import TemporaryDirectory

from isaacsim import SimulationApp

ASSET_ROOT = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1"
WAREHOUSE = ASSET_ROOT + "/Isaac/Environments/Simple_Warehouse/warehouse_with_forklifts.usd"
PHYSICS_DT = 0.002
CONTROL_DT = 0.02
RENDER_DT = 0.02


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", required=True, type=Path)
    parser.add_argument("--assets", type=Path,
                        default=Path(__file__).resolve().parents[2] / ".deps/rp1-partymimic")
    parser.add_argument("--scene", default=WAREHOUSE)
    parser.add_argument("--spawn", nargs=2, type=float, default=(0.0, 0.0), metavar=("X", "Y"))
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--motion-bvh", action="store_true",
                        help="Enable RTX motion compensation for moving scans")
    parser.add_argument("--navigation", action="store_true",
                        help="Publish deskewed RTX scans for FAST-LIO and let it supply odometry TF")
    return parser.parse_args()


def run(app, args, working_directory):
    import carb
    import numpy as np
    import omni.kit.commands
    import omni.replicator.core as rep
    import omni.usd
    import rclpy
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import TransformStamped, Twist
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.rotations import quat_to_rot_matrix
    from isaacsim.core.utils.viewports import set_camera_view
    from isaacsim.sensors.physics import _sensor
    from nav_msgs.msg import Odometry
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu, JointState
    from std_msgs.msg import Bool, Header
    from tf2_ros import TransformBroadcaster

    from isaac_actuators import WalkingActuators
    from isaac_rtx_scan import RtxNavigationScan
    from navigation import (COMMAND_TOPIC, HEAD_BODY, HEAD_JOINTS, IMU_FRAME, IMU_TOPIC,
                            LIDAR_FRAME, MANUAL_COMMAND_TOPIC, MID360_IMU_POSITION,
                            MID360_MOUNT_POSITION, POINT_TOPIC, READY_TOPIC, TRUTH_TOPIC)
    from velocity_policy import VelocityPolicy

    for extension in ("isaacsim.asset.importer.urdf", "isaacsim.sensors.rtx", "isaacsim.ros2.bridge"):
        enable_extension(extension)
    settings = carb.settings.get_settings()
    settings.set("/persistent/isaac/asset_root/default", ASSET_ROOT)
    app.update()

    context = omni.usd.get_context()
    print(f"Importing RP1 from {args.urdf}", flush=True)
    ok, config = omni.kit.commands.execute("URDFCreateImportConfig")
    if not ok:
        raise RuntimeError("Could not initialize the URDF importer")
    config.fix_base = False
    config.merge_fixed_joints = True
    config.import_inertia_tensor = True
    config.self_collision = False
    config.create_physics_scene = False
    config.make_default_prim = True
    robot_asset = str(working_directory / "rp1.usd")
    ok, robot_path = omni.kit.commands.execute(
        "URDFParseAndImportFile", urdf_path=str(args.urdf.resolve()), import_config=config,
        dest_path=robot_asset)
    if not ok or not robot_path:
        raise RuntimeError(f"Could not import {args.urdf}")

    print(f"Opening RP1 scene {args.scene}", flush=True)
    scene = Sdf.Layer.FindOrOpen(args.scene)
    if not scene or scene.pseudoRoot.GetInfo("metersPerUnit") != 1.0:
        raise RuntimeError("Could not open a meter-scale warehouse scene")
    path = str(working_directory / "rp1_warehouse.usda")
    layer_stage = Usd.Stage.CreateNew(path)
    UsdGeom.SetStageUpAxis(layer_stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(layer_stage, 1.0)
    layer_stage.SetEndTimeCode(24 * 3600)
    layer_stage.GetRootLayer().subLayerPaths = [scene.identifier]
    root = layer_stage.DefinePrim("/rp1", "Xform")
    root.GetReferences().AddReference(robot_asset)
    layer_stage.GetRootLayer().Save()
    if not context.open_stage(path):
        raise RuntimeError(f"Could not open local stage {path}")
    stage = context.get_stage()
    prims = list(Usd.PrimRange(stage.GetPrimAtPath("/rp1")))
    articulation = next(prim for prim in prims if prim.HasAPI(UsdPhysics.ArticulationRootAPI))
    head = next(prim for prim in prims if prim.GetName() == HEAD_BODY)
    for prim in prims:
        drive = UsdPhysics.DriveAPI.Get(prim, "angular")
        if drive:
            drive.GetStiffnessAttr().Set(0.0)
            drive.GetDampingAttr().Set(0.0)
    settings = PhysxSchema.PhysxArticulationAPI.Apply(articulation)
    settings.CreateSolverPositionIterationCountAttr(8)
    settings.CreateSolverVelocityIterationCountAttr(4)
    robot = SingleArticulation(prim_path=str(articulation.GetPath()), name="rp1")

    def create_lidar():
        # Use the 360-degree rotary profile with the same upright axes as the IMU.
        ok, lidar = omni.kit.commands.execute(
            "IsaacSensorCreateRtxLidar", path="/rtx_lidar", parent=str(head.GetPath()),
            config="Example_Rotary", translation=MID360_MOUNT_POSITION,
            orientation=Gf.Quatd(1.0, 0.0, 0.0, 0.0))
        if not ok or not lidar:
            raise RuntimeError("Could not create the RTX LiDAR")
        product = rep.create.render_product(lidar.GetPath(), (1, 1), name="rp1_lidar")
        return lidar, product

    if not args.navigation:
        lidar, lidar_product = create_lidar()
        writer = rep.writers.get("RtxLidarROS2PublishPointCloudBuffer")
        writer.initialize(topicName=POINT_TOPIC, frameId=LIDAR_FRAME, queueSize=5)
        writer.attach([lidar_product])

    ok, imu = omni.kit.commands.execute(
        "IsaacSensorCreateImuSensor", path="/imu", parent=str(head.GetPath()),
        translation=Gf.Vec3d(*MID360_IMU_POSITION), sensor_period=0.01)
    if not ok or not imu:
        raise RuntimeError("Could not create the RP1 IMU")
    imu_interface = _sensor.acquire_imu_sensor_interface()

    physics_scene = next((prim for prim in stage.Traverse()
                          if prim.IsA(UsdPhysics.Scene)), None)
    sim = SimulationContext(physics_dt=PHYSICS_DT, rendering_dt=RENDER_DT,
                            physics_prim_path=str(physics_scene.GetPath()) if physics_scene else None,
                            backend="numpy", device="cpu")
    print(f"Initializing physics for {robot_path}", flush=True)
    policy = VelocityPolicy(args.assets, PHYSICS_DT, CONTROL_DT)
    active = policy.active
    names = [policy.names[i].replace("_wrist_roll_joint", "_wrist_joint") for i in active]
    motors = WalkingActuators(names, policy.default[active])
    names.extend(HEAD_JOINTS)
    if args.navigation and args.headless:
        sim.set_block_on_render(False)
    sim.initialize_physics()
    robot.initialize(physics_sim_view=sim.physics_sim_view)
    indices = np.array([robot.get_dof_index(name) for name in names])
    motor_view = sim.physics_sim_view.create_articulation_view(robot.prim_path)
    motors.apply_to_physx(motor_view, indices[:len(active)])
    positions = policy.initial_position.copy()
    velocities = np.zeros_like(positions)
    robot.set_world_pose(np.array([*args.spawn, policy.initial_root[2]]),
                         np.array(policy.initial_root[3:]))
    robot.set_linear_velocity(np.zeros(3))
    robot.set_angular_velocity(np.zeros(3))
    robot.set_joint_positions(np.r_[positions[active], 0.0, 0.0], joint_indices=indices)
    robot.set_joint_velocities(np.zeros(len(indices)), joint_indices=indices)
    if args.navigation:
        lidar, lidar_product = create_lidar()
        lidar.GetAttribute("omni:sensor:Core:nearRangeM").Set(.45)

    if not args.headless:
        x, y = args.spawn
        set_camera_view(eye=(x + 3.4, y + 3.8, 2.1), target=(x, y, 0.65))

    rclpy.init()
    node = rclpy.create_node("rp1_isaac_simulation")
    tf = TransformBroadcaster(node)
    clock = node.create_publisher(Clock, "/clock", qos_profile_sensor_data)
    truth = node.create_publisher(Odometry, TRUTH_TOPIC, qos_profile_sensor_data)
    joints = node.create_publisher(JointState, "/rp1/joint_states", qos_profile_sensor_data)
    imu_pub = node.create_publisher(Imu, IMU_TOPIC, qos_profile_sensor_data)
    scan = None
    if args.navigation:
        scan = RtxNavigationScan(rep, lidar_product, node, POINT_TOPIC, LIDAR_FRAME, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        ready = node.create_publisher(Bool, READY_TOPIC, latched)
        fallen_state = node.create_publisher(Bool, "/rp1/fallen", latched)
        ready.publish(Bool(data=True))
        fallen_state.publish(Bool(data=False))
    commands = {}
    limits = np.array([0.35, 0.20, 0.50])

    def receive(msg, topic):
        values = np.array([msg.linear.x, msg.linear.y, msg.angular.z])
        commands[topic] = (time.monotonic(), np.clip(values, -limits, limits)
                           if np.isfinite(values).all() else np.zeros(3))

    for topic in (COMMAND_TOPIC, MANUAL_COMMAND_TOPIC):
        node.create_subscription(Twist, topic, lambda msg, key=topic: receive(msg, key), 1)

    tick = 0
    fallen = False
    decimation = round(CONTROL_DT / PHYSICS_DT)
    target = positions.copy()
    imu_path = str(imu.GetPath())
    head_path = head.GetPath()
    zero_command = np.zeros(3)

    def stamp(seconds):
        sec, nanosec = divmod(round(seconds * 1e9), 1_000_000_000)
        return Time(sec=sec, nanosec=nanosec)

    def send_transform(header, child, position, orientation):
        msg = TransformStamped(header=header, child_frame_id=child)
        t, q = msg.transform.translation, msg.transform.rotation
        t.x, t.y, t.z = map(float, position)
        q.w, q.x, q.y, q.z = map(float, orientation)
        tf.sendTransform(msg)

    def physics_step(dt):
        nonlocal tick, fallen, target
        tick += 1
        position, orientation = robot.get_world_pose()
        rotation = quat_to_rot_matrix(orientation)
        gravity = -rotation[2]
        q = robot.get_joint_positions(joint_indices=indices)
        dq = robot.get_joint_velocities(joint_indices=indices)
        if not fallen and (position[2] < 0.5 or gravity[2] > -0.5):
            fallen = True
            if args.navigation:
                ready.publish(Bool(data=False))
                fallen_state.publish(Bool(data=True))
            node.get_logger().error(f"RP1 fell after {tick * PHYSICS_DT:.2f} s at z={position[2]:.3f} m")
        if fallen:
            robot.set_joint_efforts(np.zeros(len(indices)), joint_indices=indices)
            return
        if tick % decimation == 1:
            now = time.monotonic()
            requested = zero_command
            for topic, timeout in ((MANUAL_COMMAND_TOPIC, 0.4), (COMMAND_TOPIC, 0.5)):
                last, value = commands.get(topic, (-math.inf, zero_command))
                if now - last <= timeout:
                    requested = value
                    break
            policy.command[:] = requested
            positions[active], velocities[active] = q[:len(active)], dq[:len(active)]
            angular = rotation.T @ robot.get_angular_velocity()
            target = policy.target(0, positions, velocities, orientation, angular, gravity)
        filtered = policy.filter_target(target)[active]
        effort = motors.effort(filtered, q[:len(active)], dq[:len(active)])
        head_effort = np.clip(-4.0 * q[-2:] - 0.12 * dq[-2:], -2.0, 2.0)
        robot.set_joint_efforts(np.r_[effort, head_effort], joint_indices=indices)

    def publish_state():
        # The RTX writer uses the same Isaac timeline for its point clouds.
        seconds = sim.current_time
        now = stamp(seconds)
        clock.publish(Clock(clock=now))
        header = Header(stamp=now, frame_id="odom")
        position, orientation = robot.get_world_pose()
        odom = Odometry(header=header, child_frame_id="base")
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        p.x, p.y, p.z = map(float, position)
        q.w, q.x, q.y, q.z = map(float, orientation)
        rotation = quat_to_rot_matrix(orientation)
        v, w = odom.twist.twist.linear, odom.twist.twist.angular
        v.x, v.y, v.z = map(float, rotation.T @ robot.get_linear_velocity())
        w.x, w.y, w.z = map(float, rotation.T @ robot.get_angular_velocity())
        truth.publish(odom)
        joints.publish(JointState(header=Header(stamp=now), name=names,
                                  position=robot.get_joint_positions(joint_indices=indices).tolist(),
                                  velocity=robot.get_joint_velocities(joint_indices=indices).tolist()))
        if not args.navigation:
            send_transform(header, "base", position, orientation)

        xform_cache = UsdGeom.XformCache()
        head_world = xform_cache.GetLocalToWorldTransform(stage.GetPrimAtPath(head_path))
        for frame, offset in ((LIDAR_FRAME, MID360_MOUNT_POSITION), (IMU_FRAME, MID360_IMU_POSITION)):
            translation = rotation.T @ (np.asarray(head_world.Transform(Gf.Vec3d(*offset))) - position)
            base_orientation = Gf.Quatd(float(orientation[0]), Gf.Vec3d(*map(float, orientation[1:])))
            head_orientation = base_orientation.GetInverse() * head_world.ExtractRotationQuat()
            send_transform(Header(stamp=now, frame_id="base"), frame, translation,
                           (head_orientation.GetReal(), *head_orientation.GetImaginary()))
        if scan is not None:
            scan.update(now, xform_cache.GetLocalToWorldTransform(lidar).GetInverse())
        reading = imu_interface.get_sensor_reading(imu_path, use_latest_data=True, read_gravity=True)
        if reading.is_valid:
            msg = Imu(header=Header(stamp=stamp(reading.time), frame_id=IMU_FRAME))
            msg.orientation_covariance[0] = -1.0
            a, w = msg.linear_acceleration, msg.angular_velocity
            a.x, a.y, a.z = reading.lin_acc_x, reading.lin_acc_y, reading.lin_acc_z
            w.x, w.y, w.z = reading.ang_vel_x, reading.ang_vel_y, reading.ang_vel_z
            imu_pub.publish(msg)

    sim.add_physics_callback("rp1_policy", physics_step)
    node.get_logger().info(f"RP1 in {args.scene} listening on {COMMAND_TOPIC}; RTX cloud is {POINT_TOPIC}")
    try:
        while app.is_running():
            rclpy.spin_once(node, timeout_sec=0.0)
            sim.step(render=True)
            if sim.is_playing():
                publish_state()
    finally:
        sim.remove_physics_callback("rp1_policy")
        if scan is None:
            writer.detach()
        else:
            scan.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    args = parse_args()
    if not args.urdf.is_file():
        raise SystemExit(f"RP1 URDF not found: {args.urdf}")
    motion_args = ["--/renderer/raytracingMotion/enabled=true",
                   "--/renderer/raytracingMotion/enabledForHydraEngines=0,1,2,3,4"] if args.motion_bvh else []
    if args.navigation:
        motion_args += ["--/persistent/physics/overrideGPUSettings=0",
                        "--/physics/cooking/ujitsoCollisionCooking=false"]
    application = SimulationApp({
        "headless": args.headless, "multi_gpu": False, "create_new_stage": False,
        "width": 1280, "height": 720,
        "disable_viewport_updates": args.navigation and args.headless,
        "sync_loads": not (args.navigation and args.headless),
        "extra_args": motion_args,
    })
    try:
        with TemporaryDirectory(prefix="rp1-isaac-") as folder:
            run(application, args, Path(folder))
    finally:
        application.close()
