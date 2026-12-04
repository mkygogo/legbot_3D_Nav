"""Run the 24-DoF RP1 velocity policy in a CPU-only ROS 2 MuJoCo node."""

import argparse
import math
import time
from contextlib import nullcontext
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState, PointCloud2
from std_msgs.msg import Bool

from mujoco_sensors import SENSOR_SITE_GROUP, MujocoSensors, add_sensors, sim_stamp
from navigation import (
    CAMERA_FRAME, CAMERA_TOPIC, COMMAND_TOPIC, FALLEN_TOPIC, HEAD_AVAILABLE_TOPIC, HEAD_BODY,
    HEAD_CAMERA_FOVY, HEAD_CAMERA_HEIGHT, HEAD_CAMERA_POSITION, HEAD_CAMERA_WIDTH,
    HEAD_COMMAND_TOPIC, HEAD_JOINTS, MANUAL_COMMAND_TOPIC, READY_TOPIC, TRUTH_TOPIC,
)

from velocity_policy import VelocityPolicy

PHYSICS_DT = 0.002
CONTROL_DT = 0.02
COMMAND_TIMEOUT = 0.5
MANUAL_TIMEOUT = 0.4
MANUAL_STEP = np.array([0.65, 0.60, 0.55]) * CONTROL_DT


def load_model(path, scene=None, localize=False, gui=False, mid360=False, camera=False):
    root = ET.parse(path).getroot()
    world = root.find('worldbody')
    assets = root.find('asset')
    if not gui:
        for body in world.iter('body'):
            for geom in body.findall("geom[@class='visual']"):
                body.remove(geom)
    used_meshes = {geom.get('mesh') for geom in world.iter('geom')}
    meshdir = path.parent / root.find('compiler').attrib['meshdir']
    for mesh in assets.findall('mesh'):
        filename = Path(mesh.attrib['file'])
        if mesh.get('name', filename.stem) in used_meshes:
            mesh.set('file', str((meshdir / filename).resolve()))
        else:
            assets.remove(mesh)
    if scene is None:
        ET.SubElement(world, 'geom', name='floor', type='plane', size='0 0 0.1',
                      friction='0.9 0.005 0.0001', condim='4')
    else:
        terrain = ET.parse(scene).getroot()
        terrain_assets = terrain.find('asset')
        if terrain_assets is not None:
            assets.extend(terrain_assets)
        world.extend(terrain.findall('worldbody/*'))
    if localize:
        add_sensors(root, world, mid360)
    if camera:
        head = world.find(f".//body[@name='{HEAD_BODY}']")
        ET.SubElement(head, 'camera', name=CAMERA_FRAME, fovy=str(HEAD_CAMERA_FOVY),
                      pos=' '.join(map(str, HEAD_CAMERA_POSITION)), xyaxes='0 -1 0 0 0 1')
    root.find('option').set('timestep', str(PHYSICS_DT))
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))


class Rp1Simulation(Node):
    def __init__(self, model_path, assets, scene=None, localize=False, gui=False, mid360_table=None,
                 camera=False):
        super().__init__('rp1_mujoco_simulation')
        self.model = load_model(model_path, scene, localize, gui, mid360_table is not None, camera)
        self.data = mujoco.MjData(self.model)
        self.policy = VelocityPolicy(assets, PHYSICS_DT, CONTROL_DT)
        controlled_joints = [
            self.policy.names[i].replace('_wrist_roll_joint', '_wrist_joint') for i in self.policy.active
        ]
        self.joint_names = [*controlled_joints, *HEAD_JOINTS]
        if self.model.nu != len(self.joint_names) or self.model.nq != 7 + len(self.joint_names):
            raise ValueError('Expected a free-base RP1 with 24 walking actuators and two head actuators')
        joints = [self.model.joint(name) for name in self.joint_names]
        self.state_position_ids = np.array([joint.qposadr[0] for joint in joints])
        self.state_velocity_ids = np.array([joint.dofadr[0] for joint in joints])
        self.position_ids = self.state_position_ids[:len(controlled_joints)]
        self.velocity_ids = self.state_velocity_ids[:len(controlled_joints)]
        self.motor_ids = np.array([self.model.actuator(name).id for name in controlled_joints])
        self.head_motors = {name: self.model.actuator(name).id for name in HEAD_JOINTS}
        self.data.qpos[self.position_ids] = self.policy.initial_position[self.policy.active]
        mujoco.mj_forward(self.model, self.data)
        self.base_id = self.model.body('base_link').id
        self.local_velocity = np.zeros(6)
        self.positions = self.policy.initial_position.copy()
        self.velocities = np.zeros_like(self.positions)
        self.nav_command = np.zeros(3)
        self.manual_command = np.zeros(3)
        self.last_command_time = -math.inf
        self.last_manual_time = -math.inf
        self.create_subscription(Twist, COMMAND_TOPIC, self.receive_command, 1)
        self.create_subscription(Twist, MANUAL_COMMAND_TOPIC, self.receive_manual_command, 1)
        self.create_subscription(JointState, HEAD_COMMAND_TOPIC, self.receive_head_command, 1)
        self.head_available = False
        self.head_locked_until = 0.4
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.head_available_pub = self.create_publisher(Bool, HEAD_AVAILABLE_TOPIC, latched)
        self.head_available_pub.publish(Bool(data=False))
        self.camera_pub = self.create_publisher(Image, CAMERA_TOPIC, qos_profile_sensor_data) if camera else None
        self.sensors = MujocoSensors(self, self.model, self.data, mid360_table) if localize else None
        self.mid360 = self.sensors.mid360 if self.sensors is not None else None
        self.frame = 0
        self.fallen = False
        self.fallen_pub = self.create_publisher(Bool, FALLEN_TOPIC, latched)
        self.fallen_pub.publish(Bool(data=False))
        self.last_odom = self.last_cloud = -math.inf
        self.ready = None
        if localize:
            self.create_subscription(Odometry, '/fast_lio/odometry_base', self.receive_odom,
                                     qos_profile_sensor_data)
            self.create_subscription(PointCloud2, '/fast_lio/cloud_registered', self.receive_cloud,
                                     qos_profile_sensor_data)
            self.ready_pub = self.create_publisher(Bool, READY_TOPIC, latched)
        self.clock_pub = self.create_publisher(Clock, '/clock', qos_profile_sensor_data)
        self.truth_pub = self.create_publisher(Odometry, TRUTH_TOPIC, qos_profile_sensor_data)
        self.joint_pub = self.create_publisher(JointState, '/rp1/joint_states', qos_profile_sensor_data)

    def receive_command(self, msg):
        if self.fallen:
            return
        command = (msg.linear.x, msg.linear.y, msg.angular.z)
        if all(map(math.isfinite, command)):
            self.nav_command[:] = command
            self.last_command_time = time.monotonic()
        else:
            self.nav_command.fill(0)

    def receive_manual_command(self, msg):
        command = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not self.fallen and all(map(math.isfinite, command)):
            self.manual_command[:] = command
            self.last_manual_time = time.monotonic()

    def receive_head_command(self, msg):
        if not self.head_available or self.body_is_moving() or not msg.name or len(msg.name) != len(msg.position):
            return
        if len(set(msg.name)) != len(msg.name) or not all(name in self.head_motors for name in msg.name):
            return
        if not all(map(math.isfinite, msg.position)):
            return
        for name, target in zip(msg.name, msg.position):
            motor = self.head_motors[name]
            lower, upper = self.model.actuator_ctrlrange[motor]
            self.data.ctrl[motor] = min(max(target, lower), upper)

    def body_is_moving(self):
        vx, vy, yaw = self.policy.command
        return (math.hypot(vx, vy) > 0.02 or abs(yaw) > 0.025
                or math.hypot(*self.local_velocity[3:5]) > 0.08
                or abs(self.local_velocity[2]) > 0.12)

    def update_head_lock(self):
        if self.body_is_moving():
            self.head_locked_until = self.data.time + 0.35
        available = not self.fallen and self.data.time >= self.head_locked_until
        if not available:
            for motor in self.head_motors.values():
                self.data.ctrl[motor] = 0.0
        if available != self.head_available:
            self.head_available = available
            self.head_available_pub.publish(Bool(data=available))

    def receive_odom(self, msg):
        point = msg.pose.pose.position
        if msg.header.frame_id == 'odom' and all(map(math.isfinite, (point.x, point.y, point.z))):
            self.last_odom = time.monotonic()

    def receive_cloud(self, msg):
        if msg.header.frame_id == 'odom' and msg.width:
            self.last_cloud = time.monotonic()

    def step(self):
        now = time.monotonic()
        gravity = -self.data.xmat[self.base_id].reshape(3, 3)[2]
        if not self.fallen and (self.data.qpos[2] < 0.5 or gravity[2] > -0.5):
            self.fallen = True
            self.fallen_pub.publish(Bool(data=True))
            self.data.ctrl.fill(0)
            self.get_logger().warning(
                f'RP1 fell at {self.data.time:.2f} s in MuJoCo '
                f'(base height {self.data.qpos[2]:.2f} m, command {self.policy.command}). '
                'Walking is disabled. Restart the simulation to stand up.')
        ready = not self.fallen and (
            self.sensors is None or now - min(self.last_odom, self.last_cloud) <= 0.75)
        if self.sensors is not None and ready != self.ready:
            self.ready = ready
            self.ready_pub.publish(Bool(data=ready))
        if not ready:
            self.nav_command.fill(0)
            self.manual_command.fill(0)
            self.policy.command.fill(0)
        elif now - self.last_manual_time <= MANUAL_TIMEOUT:
            if self.manual_command.any():
                delta = self.manual_command - self.policy.command
                self.policy.command += np.clip(delta, -MANUAL_STEP, MANUAL_STEP)
            else:
                self.policy.command.fill(0)
        elif now - self.last_command_time <= COMMAND_TIMEOUT:
            self.policy.command[:] = self.nav_command
        else:
            self.policy.command.fill(0)
        self.update_head_lock()
        active = self.policy.active
        if not self.fallen:
            self.positions[active] = self.data.qpos[self.position_ids]
            self.velocities[active] = self.data.qvel[self.velocity_ids]
            target = self.policy.target(0, self.positions, self.velocities,
                                        self.data.xquat[self.base_id], self.local_velocity[:3], gravity)
        for substep in range(round(CONTROL_DT / PHYSICS_DT)):
            if not self.fallen:
                filtered = self.policy.filter_target(target)[active]
                self.data.ctrl[self.motor_ids] = (
                    self.policy.kp[active] * (filtered - self.data.qpos[self.position_ids])
                    - self.policy.kd[active] * self.data.qvel[self.velocity_ids]
                )
            stamp = self.data.time
            if self.mid360 is not None:
                # mj_step integrates qpos after kinematics. Refresh the sensor
                # pose so the ray batch and its timestamp describe the same state.
                mujoco.mj_kinematics(self.model, self.data)
                self.mid360.sample(stamp)
            mujoco.mj_step(self.model, self.data)
            if self.sensors is not None and substep % 2 == 0:
                self.sensors.publish_imu(stamp)
        self.frame += 1
        self.publish_state()

    def publish_state(self):
        # Update kinematics to match the just-integrated state and timestamp.
        mujoco.mj_forward(self.model, self.data)
        # The policy uses the base/IMU axes. mjOBJ_BODY instead uses the principal inertia axes.
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_XBODY,
                                 self.base_id, self.local_velocity, 1)
        clock = Clock()
        clock.clock = sim_stamp(self.data.time)
        self.clock_pub.publish(clock)
        if self.mid360 is not None:
            self.sensors.publish_mount(clock.clock)
        if self.sensors is not None and self.frame % 5 == 0:
            self.sensors.publish_cloud(self.data.time)
        state = Odometry()
        state.header.stamp = clock.clock
        state.header.frame_id = 'world'
        state.child_frame_id = 'rp1_base_truth'
        p, q = state.pose.pose.position, state.pose.pose.orientation
        p.x, p.y, p.z = map(float, self.data.xpos[self.base_id])
        q.w, q.x, q.y, q.z = map(float, self.data.xquat[self.base_id])
        angular, linear = state.twist.twist.angular, state.twist.twist.linear
        angular.x, angular.y, angular.z, linear.x, linear.y, linear.z = map(float, self.local_velocity)
        self.truth_pub.publish(state)
        joints = JointState()
        joints.header.stamp = clock.clock
        joints.name = self.joint_names
        joints.position = self.data.qpos[self.state_position_ids].tolist()
        joints.velocity = self.data.qvel[self.state_velocity_ids].tolist()
        self.joint_pub.publish(joints)

    def render_camera(self, renderer, options):
        if self.frame % 5 or not self.camera_pub.get_subscription_count():
            return
        renderer.update_scene(self.data, camera=CAMERA_FRAME, scene_option=options)
        rgb = renderer.render()
        msg = Image(height=HEAD_CAMERA_HEIGHT, width=HEAD_CAMERA_WIDTH, encoding='rgb8',
                    step=HEAD_CAMERA_WIDTH * 3, data=rgb.tobytes())
        msg.header.frame_id = CAMERA_FRAME
        msg.header.stamp = sim_stamp(self.data.time)
        self.camera_pub.publish(msg)


def open_viewer(node):
    from mujoco import viewer

    window = viewer.launch_passive(node.model, node.data, show_left_ui=False, show_right_ui=False)
    with window.lock():
        window.opt.geomgroup[3] = 0
        window.opt.sitegroup[SENSOR_SITE_GROUP] = 0
        window.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        window.cam.trackbodyid = node.base_id
        window.cam.distance = 5
        window.cam.azimuth = 135
        window.cam.elevation = -25
    return window


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    parser.add_argument('assets', type=Path)
    parser.add_argument('--scene', type=Path, help='MuJoCo terrain scene XML')
    parser.add_argument('--localize', action='store_true')
    parser.add_argument('--mid360-table', type=Path, help='MID-360 pattern for the localization stream')
    parser.add_argument('--gui', action='store_true', help='Show the native MuJoCo viewer')
    parser.add_argument('--camera', action='store_true', help='Publish the RP1 head camera')
    args = parser.parse_args()
    if args.mid360_table is not None and not args.localize:
        parser.error('--mid360-table requires --localize')
    rclpy.init()
    node = None
    renderer = None
    try:
        node = Rp1Simulation(args.model, args.assets, args.scene, args.localize, args.gui,
                             args.mid360_table, args.camera)
        with open_viewer(node) if args.gui else nullcontext() as window:
            if args.camera:
                renderer = mujoco.Renderer(node.model, height=HEAD_CAMERA_HEIGHT, width=HEAD_CAMERA_WIDTH)
                options = mujoco.MjvOption()
                options.geomgroup[3] = 0
                options.sitegroup[SENSOR_SITE_GROUP] = 0
            node.get_logger().info('MuJoCo physics and policy running on CPU, listening on /rp1/cmd_vel')
            while rclpy.ok():
                begin = time.monotonic()
                # Service commands as well as localization streams within a control tick.
                for _ in range(3 if args.localize else 1):
                    rclpy.spin_once(node, timeout_sec=0)
                viewing = window is not None and window.is_running()
                with window.lock() if viewing else nullcontext():
                    node.step()
                    if renderer is not None:
                        node.render_camera(renderer, options)
                if viewing and node.frame % 2 == 0:
                    window.sync(state_only=True)
                time.sleep(max(0.0, CONTROL_DT - (time.monotonic() - begin)))
    except KeyboardInterrupt:
        pass
    finally:
        if renderer is not None:
            renderer.close()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
