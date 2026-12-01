"""Run the 24-DoF RP1 velocity policy in a CPU-only ROS 2 MuJoCo node."""

import argparse
import math
import time
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

from velocity_policy import VelocityPolicy

PHYSICS_DT = 0.002
CONTROL_DT = 0.02
COMMAND_TIMEOUT = 0.5


def load_model(path):
    root = ET.parse(path).getroot()
    world = root.find('worldbody')
    # The official 24-axis description uses primitive collision geometry and
    # explicit inertias. The headless test needs only those, so skip mesh assets.
    for body in world.iter('body'):
        for geom in body.findall("geom[@class='visual']"):
            body.remove(geom)
    root.remove(root.find('asset'))
    ET.SubElement(world, 'geom', name='floor', type='plane', size='0 0 0.1',
                  friction='0.9 0.005 0.0001', condim='4')
    root.find('option').set('timestep', str(PHYSICS_DT))
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))


class Rp1Simulation(Node):
    def __init__(self, model_path, assets):
        super().__init__('rp1_mujoco_simulation')
        self.model = load_model(model_path)
        self.data = mujoco.MjData(self.model)
        self.policy = VelocityPolicy(assets, PHYSICS_DT, CONTROL_DT)
        self.controlled_joints = [
            self.policy.names[i].replace('_wrist_roll_joint', '_wrist_joint') for i in self.policy.active
        ]
        if self.model.nu != len(self.controlled_joints) or self.model.nq != 7 + len(self.controlled_joints):
            raise ValueError('Expected the official free-base RP1 model with 24 actuators')
        joints = [self.model.joint(name) for name in self.controlled_joints]
        self.position_ids = np.array([joint.qposadr[0] for joint in joints])
        self.velocity_ids = np.array([joint.dofadr[0] for joint in joints])
        self.motor_ids = np.array([self.model.actuator(name).id for name in self.controlled_joints])
        self.data.qpos[self.position_ids] = self.policy.initial_position[self.policy.active]
        mujoco.mj_forward(self.model, self.data)
        self.base_id = self.model.body('base_link').id
        self.local_velocity = np.zeros(6)
        self.positions = self.policy.initial_position.copy()
        self.velocities = np.zeros_like(self.positions)
        self.last_command_time = -math.inf
        self.create_subscription(Twist, '/rp1/cmd_vel', self.receive_command, 1)
        self.clock_pub = self.create_publisher(Clock, '/clock', qos_profile_sensor_data)
        self.truth_pub = self.create_publisher(Odometry, '/rp1/ground_truth', qos_profile_sensor_data)
        self.joint_pub = self.create_publisher(JointState, '/rp1/joint_states', qos_profile_sensor_data)

    def receive_command(self, msg):
        command = (msg.linear.x, msg.linear.y, msg.angular.z)
        if all(map(math.isfinite, command)):
            self.policy.command[:] = command
            self.last_command_time = time.monotonic()
        else:
            self.policy.command.fill(0)

    def step(self):
        if time.monotonic() - self.last_command_time > COMMAND_TIMEOUT:
            self.policy.command.fill(0)
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY,
                                 self.base_id, self.local_velocity, 1)
        orientation = self.data.xquat[self.base_id]
        gravity = -self.data.xmat[self.base_id].reshape(3, 3)[2]
        if self.data.qpos[2] < 0.5 or gravity[2] > -0.5:
            raise RuntimeError(f'RP1 fell at {self.data.time:.2f} s in MuJoCo '
                               f'(base height {self.data.qpos[2]:.2f} m, command {self.policy.command})')
        active = self.policy.active
        self.positions[active] = self.data.qpos[self.position_ids]
        self.velocities[active] = self.data.qvel[self.velocity_ids]
        target = self.policy.target(0, self.positions, self.velocities, orientation,
                                    self.local_velocity[:3], gravity)
        for _ in range(round(CONTROL_DT / PHYSICS_DT)):
            filtered = self.policy.filter_target(target)[active]
            self.data.ctrl[self.motor_ids] = (
                self.policy.kp[active] * (filtered - self.data.qpos[self.position_ids])
                - self.policy.kd[active] * self.data.qvel[self.velocity_ids]
            )
            mujoco.mj_step(self.model, self.data)
        self.publish_state()

    def publish_state(self):
        # Update kinematics to match the just-integrated state and timestamp.
        mujoco.mj_forward(self.model, self.data)
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY,
                                 self.base_id, self.local_velocity, 1)
        clock = Clock()
        clock.clock.sec, clock.clock.nanosec = divmod(round(self.data.time * 1e9), 1_000_000_000)
        self.clock_pub.publish(clock)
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
        joints.name = self.controlled_joints
        joints.position = self.data.qpos[self.position_ids].tolist()
        joints.velocity = self.data.qvel[self.velocity_ids].tolist()
        self.joint_pub.publish(joints)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    parser.add_argument('assets', type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = None
    try:
        node = Rp1Simulation(args.model, args.assets)
        node.get_logger().info('CPU-only MuJoCo simulation ready on /rp1/cmd_vel')
        while rclpy.ok():
            begin = time.monotonic()
            rclpy.spin_once(node, timeout_sec=0)
            node.step()
            time.sleep(max(0.0, CONTROL_DT - (time.monotonic() - begin)))
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
