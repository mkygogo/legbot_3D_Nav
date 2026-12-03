"""Adapt RoboParty's 24-actuator flat-ground policy to the RP1 simulation."""

from collections import deque

import numpy as np
import onnxruntime as ort
import yaml


class VelocityPolicy:
    def __init__(self, assets, physics_dt, control_dt):
        reference = yaml.safe_load((assets / 'rp1_mlp.yaml').read_text())
        deployment = yaml.safe_load((assets / 'velocity/default.yaml').read_text())
        params = deployment['inference_node']['ros__parameters']
        self.names = reference['policy_joint_names']
        # The 24-axis policy's single wrist axis is the 28-axis model's wrist roll.
        self.active = np.array([i for i, name in enumerate(self.names)
                                if not name.endswith(('_wrist_pitch_joint', '_wrist_yaw_joint'))])
        self.default = np.zeros(len(self.names))
        self.default[self.active] = params['joint_default_angle']
        self.kp = np.array([reference['joint_kp'][name] for name in self.names])
        self.kd = np.array([reference['joint_kd'][name] for name in self.names])
        self.effort = 4 * self.kp * np.array([reference['action_scale'][name] for name in self.names])
        self.kp[self.active] = params['kp']
        self.kd[self.active] = params['kd']
        self.initial_position = self.default.copy()
        self.initial_root = [0, 0, 0.78, 1, 0, 0, 0]
        self.command_limits = np.asarray(params['clip_cmd']).reshape(3, 2)
        self.command = np.zeros(3)
        self.action_scale = np.asarray(params['action_scale'])
        self.alpha = 1 - (1 - params['act_alpha']) ** (physics_dt / params['dt'])
        self.filtered = self.default.copy()
        self.action = np.zeros(len(self.active))
        self.history = deque(maxlen=params['frame_stacks'][0])
        options = ort.SessionOptions()
        options.intra_op_num_threads = params['intra_threads']
        self.session = ort.InferenceSession(str(assets / 'velocity' / params['model_names'][0]), options,
                                            providers=['CPUExecutionProvider'])
        self.input = self.session.get_inputs()[0]
        if (len(self.active) != params['joint_num'] or self.input.shape[-1] != 243
                or not np.isclose(params['dt'] * params['decimation'], control_dt)
                or params['obs_stack_orders'] != ['obs_major']
                or params['obs_layouts'] != ['ang_vel:3, gravity_b:3, cmd_vel:3, dof_pos:24, dof_vel:24, last_action:24']
                or params['usd2urdf'] != list(range(24))):
            raise ValueError('Unexpected RP1 24-axis locomotion policy interface')

    def target(self, _, position, velocity, __, angular_body, gravity_body):
        command = np.clip(self.command, self.command_limits[:, 0], self.command_limits[:, 1])
        # Store an independent sample because simulation buffers are reused each tick.
        fields = (angular_body.copy(), gravity_body.copy(), command, (position - self.default)[self.active],
                  velocity[self.active], self.action)
        if not self.history:
            self.history.extend([fields] * self.history.maxlen)
        else:
            self.history.append(fields)
        # Each field stores three consecutive frames, oldest first.
        obs = np.concatenate([np.concatenate(history) for history in zip(*self.history)]).astype(np.float32)
        if len(self.input.shape) == 2:
            obs = obs[None]
        output, = self.session.run(None, {self.input.name: np.clip(obs, -100, 100)})
        self.action = output.reshape(-1)
        if self.action.size != len(self.active) or not np.isfinite(self.action).all():
            raise RuntimeError('RP1 velocity policy returned an invalid action')
        target = self.default.copy()
        target[self.active] += self.action_scale * self.action
        return target

    def filter_target(self, target):
        self.filtered += self.alpha * (target - self.filtered)
        return self.filtered
