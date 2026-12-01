"""Run RP1 against Gazebo Harmonic physics for motion tracking or navigation."""

import argparse
import csv
import json
import subprocess
from collections import deque
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import onnxruntime as ort
import yaml
from gz.math7 import Vector3d
from gz.sim8 import Joint, Link, Model, TestFixture, World, world_entity

CONTROL_DT = 0.02
PHYSICS_DT = 0.001
CONTROL_STEPS = round(CONTROL_DT / PHYSICS_DT)


def values(vector):
    return ' '.join(str(float(value)) for value in vector)


def add_collision(link, shape):
    collision = ET.SubElement(link, 'collision', name=shape.attrib['name'])
    geometry = ET.SubElement(collision, 'geometry')
    radius = shape.attrib['size']
    if shape.attrib['type'] == 'capsule':
        start, end = np.fromstring(shape.attrib['fromto'], sep=' ').reshape(2, 3)
        direction = end - start
        length = np.linalg.norm(direction)
        x, y, z = direction / length
        rotation = np.array([-y, x, 0, 1 + z]) if z > -0.999999 else np.array([1, 0, 0, 0])
        pose = ET.SubElement(collision, 'pose', rotation_format='quat_xyzw')
        pose.text = values(np.r_[(start + end) / 2, rotation / np.linalg.norm(rotation)])
        capsule = ET.SubElement(geometry, 'capsule')
        ET.SubElement(capsule, 'radius').text = radius
        ET.SubElement(capsule, 'length').text = str(length)
    elif shape.attrib['type'] == 'sphere':
        ET.SubElement(collision, 'pose').text = shape.attrib['pos'] + ' 0 0 0'
        ET.SubElement(ET.SubElement(geometry, 'sphere'), 'radius').text = radius
    else:
        raise ValueError(f"Unsupported MJCF collision type: {shape.attrib['type']}")
    ode = ET.SubElement(ET.SubElement(ET.SubElement(collision, 'surface'), 'friction'), 'ode')
    ET.SubElement(ode, 'mu').text = '0.9'
    ET.SubElement(ode, 'mu2').text = '0.9'


def prepare_world(assets, output, initial_root, policy, localization=False, camera=False):
    robot = assets / 'robot'
    urdf = ET.parse(robot / 'rp1.urdf')
    for element in urdf.findall('.//mesh'):
        mesh = (robot / element.attrib['filename']).resolve(strict=True)
        element.set('filename', mesh.as_uri())
    for link in urdf.findall('link'):
        for collision in link.findall('collision'):
            link.remove(collision)
    urdf_path = output / 'rp1-gazebo.urdf'
    urdf.write(urdf_path)
    converted = subprocess.run(['gz', 'sdf', '-p', str(urdf_path)],
                               check=True, text=True, stdout=subprocess.PIPE)
    model = ET.fromstring(converted.stdout).find('model')
    model.set('name', 'rp1')
    joints = {joint.get('name'): joint for joint in model.findall('joint')}
    for name, damping in zip(policy.names, policy.kd):
        # Let the physics engine integrate velocity feedback implicitly. Applying
        # Kd as explicit torque made the light wrist and ankle joints oscillate.
        coefficient = joints[name].find('axis/dynamics/damping')
        coefficient.text = str(float(coefficient.text) + damping)
    x, y, z, qw, qx, qy, qz = initial_root
    pose = ET.SubElement(model, 'pose', rotation_format='quat_xyzw')
    pose.text = values([x, y, z, qx, qy, qz, qw])

    mjcf = ET.parse(robot / 'rp1_28dof.xml')
    links = {link.attrib['name']: link for link in model.findall('link')}
    for body in mjcf.findall('.//worldbody//body'):
        for shape in body.findall("geom[@class='collision']"):
            add_collision(links[body.attrib['name']], shape)
    world = ET.parse(Path(__file__).with_name('flat.sdf'))
    scene = world.find('world')
    if localization:
        from navigation import add_navigation_sensors
        add_navigation_sensors(scene, links['base_link'], camera)
    scene.append(model)
    world_path = output / 'rp1-flat.sdf'
    ET.indent(world)
    world.write(world_path)
    return world_path


class WalkingPolicy:
    def __init__(self, assets, motion):
        config = yaml.safe_load((assets / 'rp1_mlp.yaml').read_text())
        self.names = config['policy_joint_names']
        self.default = self.by_joint(config['default_joint_pos'])
        self.scale = self.by_joint(config['action_scale'])
        self.kp = self.by_joint(config['joint_kp'])
        self.kd = self.by_joint(config['joint_kd'])
        # PartyMimic's RP1 action scale is 0.25 * effort limit / Kp.
        self.effort = 4 * self.scale * self.kp
        self.history = config['observation']['proprio']['proprio']['history_steps']
        self.future = max(config['motion']['future_steps'])
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        self.session = ort.InferenceSession(str(assets / config['model_path']), options,
                                            providers=['CPUExecutionProvider'])
        expected = {'proprio': [self.history * (3 * len(self.names) + 6)],
                    'root_quat_hist': [self.history * 8],
                    'ref_joint_pos': [(self.future + 2) * len(self.names)],
                    'ref_root': [(self.future + 2) * 7]}
        if {item.name: item.shape for item in self.session.get_inputs()} != expected:
            raise ValueError('ONNX inputs do not match the RP1 joint-reference deployment YAML')

        with np.load(motion) as clip:
            self.joint_ref = np.asarray(clip['joint_pos'], dtype=np.float32)
            self.root_ref = np.concatenate((clip['body_pos_w'][:, 0],
                                            clip['body_quat_w'][:, 0]), axis=1).astype(np.float32)
            if not np.isclose(clip['fps'].item(), 1 / CONTROL_DT):
                raise ValueError('Reference must be a PartyMimic RP1 .npz sampled at 50 Hz')
        frames = len(self.root_ref)
        if frames < 2 or self.joint_ref.shape != (frames, len(self.names)) or not (
                np.isfinite(self.joint_ref).all() and np.isfinite(self.root_ref).all()):
            raise ValueError('Reference must contain at least two finite poses in RP1 joint order')
        if not np.allclose(np.linalg.norm(self.root_ref[:, 3:], axis=1), 1, atol=0.001):
            raise ValueError('Reference root quaternions must be normalized wxyz')
        self.root_ref[:, :2] -= self.root_ref[0, :2].copy()
        self.initial_position = self.joint_ref[0]
        self.initial_root = self.root_ref[0]
        self.proprio = deque(maxlen=self.history)
        self.quat = deque(maxlen=self.history)
        self.action = np.zeros(len(self.names), dtype=np.float32)

    def by_joint(self, field):
        return np.array([field[name] for name in self.names])

    def target(self, frame, position, velocity, orientation, angular_body, gravity_body):
        observation = np.r_[position - self.default, velocity, angular_body, gravity_body, self.action]
        quat = np.r_[orientation, self.root_ref[frame, 3:]]
        if not self.proprio:
            self.proprio.extend([observation] * self.history)
            self.quat.extend([quat] * self.history)
        else:
            self.proprio.append(observation)
            self.quat.append(quat)
        indices = np.minimum(np.arange(frame, frame + self.future + 2), len(self.root_ref) - 1)
        feeds = {
            'proprio': np.asarray(self.proprio, dtype=np.float32).ravel(),
            'root_quat_hist': np.asarray(self.quat, dtype=np.float32).ravel(),
            'ref_joint_pos': self.joint_ref[indices].ravel(),
            'ref_root': self.root_ref[indices].ravel(),
        }
        self.action, = self.session.run(['action'], feeds)
        if not np.isfinite(self.action).all():
            raise RuntimeError('RP1 policy returned a non-finite action')
        return self.default + self.scale * self.action


class Simulation:
    def __init__(self, path, policy, trace=None, navigation=None):
        self.policy = policy
        self.trace = trace
        self.navigation = navigation
        self.step = 0
        self.positions = []
        self.target = policy.initial_position
        self.fixture = TestFixture(str(path))
        self.fixture.on_pre_update(self.update)
        self.fixture.finalize()
        self.server = self.fixture.server()

    def update(self, info, ecm):
        if info.paused:
            return
        if not self.step:
            model = Model(World(world_entity(ecm)).model_by_name(ecm, 'rp1'))
            self.base = Link(model.link_by_name(ecm, 'base_link'))
            self.base.enable_velocity_checks(ecm)
            self.joints = [Joint(model.joint_by_name(ecm, name)) for name in self.policy.names]
            for joint, value in zip(self.joints, self.target):
                if not joint.valid(ecm):
                    raise RuntimeError('RP1 URDF is missing a policy joint')
                joint.enable_position_check(ecm)
                joint.enable_velocity_check(ecm)
                joint.reset_position(ecm, [float(value)])
                joint.reset_velocity(ecm, [0.0])
            self.step += 1
            return
        position = np.array([joint.position(ecm)[0] for joint in self.joints])
        if (self.step - 1) % CONTROL_STEPS == 0:
            velocity = np.array([joint.velocity(ecm)[0] for joint in self.joints])
            frame = (self.step - 1) // CONTROL_STEPS
            pose = self.base.world_pose(ecm)
            point, rotation = pose.pos(), pose.rot()
            angular = rotation.rotate_vector_reverse(self.base.world_angular_velocity(ecm))
            # R^T * (0, 0, -1) is gravity in the torso frame.
            gravity = rotation.rotate_vector_reverse(Vector3d(0, 0, -1))
            root = np.array([point.x(), point.y(), point.z()])
            orientation = [rotation.w(), rotation.x(), rotation.y(), rotation.z()]
            if self.navigation is not None:
                if root[2] < 0.5 or gravity.z() > -0.5:
                    raise RuntimeError('RP1 fell in the navigation simulation')
                self.policy.command = self.navigation.update(info.sim_time, root, orientation)
            else:
                self.positions.append(root)
                self.trace.writerow([frame, *root, *self.policy.root_ref[frame, :3]])
            self.target = self.policy.target(frame, position, velocity,
                                             orientation, [angular.x(), angular.y(), angular.z()],
                                             [gravity.x(), gravity.y(), gravity.z()])
        target = self.policy.filter_target(self.target) if self.navigation is not None else self.target
        effort = self.policy.kp * (target - position)
        effort = np.clip(effort, -self.policy.effort, self.policy.effort)
        for joint, value in zip(self.joints, effort):
            joint.set_force(ecm, [float(value)])
        self.step += 1

    def run(self):
        if not self.server.run(True, len(self.policy.root_ref) * CONTROL_STEPS + 1, False):
            raise RuntimeError('Gazebo failed to run the RP1 world')
        robot = np.asarray(self.positions)
        reference = self.policy.root_ref[:, :3]
        if robot.shape != reference.shape:
            raise RuntimeError(f'Expected {len(reference)} policy steps, received {len(robot)}')
        return {
            'frames': len(robot),
            'displacement_m': float(np.linalg.norm(robot[-1, :2] - robot[0, :2])),
            'reference_displacement_m': float(np.linalg.norm(reference[-1, :2])),
            'final_xy_error_m': float(np.linalg.norm(robot[-1, :2] - reference[-1, :2])),
            'minimum_base_height_m': float(robot[:, 2].min()),
        }


def run_navigation(args):
    import rclpy
    from navigation import Navigation
    from velocity_policy import VelocityPolicy

    policy = VelocityPolicy(args.assets, PHYSICS_DT, CONTROL_DT)
    world = prepare_world(args.assets, args.output, policy.initial_root, policy,
                          localization=True, camera=args.camera)
    rclpy.init()
    node = Navigation()
    viewer = None
    try:
        simulator = Simulation(world, policy, navigation=node)
        if args.gui:
            viewer = subprocess.Popen(['gz', 'sim', '-g'])
        if not simulator.server.run(True, 0, False):
            raise RuntimeError('Gazebo failed to run the RP1 navigation world')
    finally:
        if viewer is not None and viewer.poll() is None:
            viewer.terminate()
            viewer.wait()
        node.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('assets', type=Path)
    parser.add_argument('motion', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--localize', action='store_true')
    parser.add_argument('--camera', action='store_true')
    args = parser.parse_args()
    if args.localize:
        run_navigation(args)
        return
    policy = WalkingPolicy(args.assets, args.motion)
    world = prepare_world(args.assets, args.output, policy.root_ref[0], policy)
    viewer = subprocess.Popen(['gz', 'sim', '-g']) if args.gui else None
    try:
        with (args.output / 'rp1-trace.csv').open('w', newline='') as stream:
            trace = csv.writer(stream)
            trace.writerow(['frame', 'x', 'y', 'z', 'ref_x', 'ref_y', 'ref_z'])
            metrics = Simulation(world, policy, trace).run()
        print(json.dumps(metrics, indent=2), flush=True)
        (args.output / 'rp1-metrics.json').write_text(json.dumps(metrics, indent=2) + '\n')
        if metrics['minimum_base_height_m'] < 0.55:
            raise SystemExit('RP1 fell during the reference clip')
        if viewer is not None:
            print('RP1 demo complete. Close Gazebo to exit.', flush=True)
            if viewer.wait():
                raise SystemExit('Gazebo GUI exited with an error')
    finally:
        if viewer is not None and viewer.poll() is None:
            viewer.terminate()
            viewer.wait()


if __name__ == '__main__':
    main()
