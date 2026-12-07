"""RoboParty RP1 motor parameters for CPU PhysX."""

from collections import deque
import re

import numpy as np


# RoboLab RP1_24DOF_CFG at 5be222242215741734b6ba50c2460ec0c78d68d1.
# Columns are stiffness, damping, peak torque, max speed, constant-torque speed limit and armature.
_MOTORS = (
    (r"waist|hip_(pitch|roll)|knee", (120.0, 7.5, 140.0, 13.61357, 8.37758, 0.02908560)),
    (r"hip_yaw|shoulder_pitch", (35.0, 2.5, 55.0, 16.23156, 6.28319, 0.00884000)),
    (r"ankle_(pitch|roll)", (25.0, 1.5, 64.0, 15.70796, 14.66077, 0.006266268)),
    (r"shoulder_(roll|yaw)|elbow|wrist", (12.5, 0.75, 32.0, 15.70796, 14.66077, 0.00313313)),
)


class WalkingActuators:
    def __init__(self, joint_names, initial_target):
        values = [next(params for pattern, params in _MOTORS if re.search(pattern, name))
                  for name in joint_names]
        self.kp, self.kd, self.peak, self.speed, keep_speed, self.armature = np.array(values).T
        self.saturation = self.peak / (1.0 - keep_speed / self.speed)
        # Fix the upstream training range of 0–2 physics steps at one step.
        self.targets = deque([initial_target.copy(), initial_target.copy()], maxlen=2)

    def apply_to_physx(self, articulation_view, indices):
        articulation = np.array([0], dtype=np.uint32)
        speed = articulation_view.get_dof_max_velocities().copy()
        friction = articulation_view.get_dof_friction_properties().copy()
        armature = articulation_view.get_dof_armatures().copy()
        speed[0, indices] = self.speed
        friction[0, indices] = (0.1, 0.1, 0.01)
        armature[0, indices] = self.armature
        articulation_view.set_dof_max_velocities(speed, articulation)
        articulation_view.set_dof_friction_properties(friction, articulation)
        articulation_view.set_dof_armatures(armature, articulation)

    def effort(self, target, position, velocity):
        self.targets.append(target.copy())
        pd = self.kp * (self.targets[0] - position) - self.kd * velocity
        relative_speed = velocity / self.speed
        upper = np.maximum(0.0, np.minimum(self.peak, self.saturation * (1.0 - relative_speed)))
        lower = np.minimum(0.0, np.maximum(-self.peak, self.saturation * (-1.0 - relative_speed)))
        return np.clip(pd, lower, upper)
