"""CPU MID-360 model using the scan table and measurement model from the mjlab project.

Model reference (MIT): mkygogo/livox-mid360-lidar-unitree-g1-mjlab @ 15d2daf
Scan table (MIT): TATP-233/MuJoCo-LiDAR @ e6b879d
"""

import math

import mujoco
import numpy as np
from builtin_interfaces.msg import Time
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from std_msgs.msg import Header

from navigation import LIDAR_FRAME, POINT_TOPIC

POINT_RATE = 200_000
FRAME_RATE = 10
FRAME_POINTS = POINT_RATE // FRAME_RATE
POINT_PERIOD_NS = 1_000_000_000 // POINT_RATE
MAX_RANGE = 70.0


class Mid360Lidar:
    def __init__(self, node, model, data, site, groups, scan_table, timestep):
        self.model = model
        self.data = data
        self.site = site
        self.groups = groups
        self.publisher = node.create_publisher(CustomMsg, POINT_TOPIC, 10)
        self.rays_per_step = round(POINT_RATE * timestep)
        angles = np.load(scan_table, allow_pickle=False)
        if (angles.ndim != 2 or angles.shape[1] != 2 or not len(angles)
                or len(angles) % self.rays_per_step or FRAME_POINTS % self.rays_per_step
                or not np.isfinite(angles).all()):
            raise ValueError('Invalid MID-360 scan table or simulation timestep')
        azimuth, pitch = angles.T
        self.rays = np.column_stack((np.cos(pitch) * np.cos(azimuth),
                                     np.cos(pitch) * np.sin(azimuth), np.sin(pitch)))
        self.azimuth = azimuth
        self.pitch = pitch
        self.geomids = np.empty(self.rays_per_step, dtype=np.int32)
        self.distances = np.empty(self.rays_per_step)
        self.normals = np.empty((self.rays_per_step, 3))
        colors = model.geom_rgba[:, :3].copy()
        has_material = model.geom_matid >= 0
        colors[has_material] = model.mat_rgba[model.geom_matid[has_material], :3]
        self.reflectivity = np.clip(colors @ [0.2126, 0.7152, 0.0722], 0.05, 0.95)
        self.range_exponent = math.log(70.0 / 40.0) / math.log(8.0)
        self.rng = np.random.default_rng(360)
        self.table_index = 0
        self.slot = 0
        self.timebase = 0
        self.points = []

    def sample(self, seconds):
        if self.slot == 0:
            self.timebase = round(seconds * 1e9)
        end = self.table_index + self.rays_per_step
        batch = slice(self.table_index, end)
        rays = self.rays[batch]
        world_rays = rays @ self.site.xmat.reshape(3, 3).T
        mujoco.mj_multiRay(self.model, self.data, self.site.xpos, world_rays.ravel(),
                           self.groups, True, -1, self.geomids, self.distances,
                           self.normals.ravel(), self.rays_per_step, MAX_RANGE)

        hits = (self.geomids >= 0) & (self.distances >= 0.1) & (self.distances <= MAX_RANGE)
        reflectivity = np.zeros(self.rays_per_step)
        reflectivity[hits] = self.reflectivity[self.geomids[hits]] * np.clip(
            np.abs(np.sum(self.normals[hits] * world_rays[hits], axis=1)), 0.0, 1.0)
        limit = 40.0 * (reflectivity / 0.1) ** self.range_exponent
        valid = hits & (self.distances <= limit)
        false_returns = self.rng.random(self.rays_per_step) < 1e-4
        distances = self.distances.copy()
        distances[false_returns] = self.rng.uniform(0.1, 40.0, int(false_returns.sum()))
        reflectivity[false_returns] = self.rng.uniform(0.0, 0.06, int(false_returns.sum()))
        indices = np.flatnonzero(valid | false_returns)
        distances = distances[indices]
        sigma = np.interp(distances, [0.2, 10.0], [0.03, 0.02])
        distances = np.clip(distances + self.rng.normal(0.0, sigma), 0.1, MAX_RANGE)
        angles = self.rng.normal(0.0, math.radians(0.15), (2, len(indices)))
        azimuth = self.azimuth[batch][indices] + angles[0]
        pitch = self.pitch[batch][indices] + angles[1]
        xyz = np.rint(1000 * distances[:, None] * np.column_stack((
            np.cos(pitch) * np.cos(azimuth), np.cos(pitch) * np.sin(azimuth), np.sin(pitch)))) / 1000
        offsets = (self.slot + indices) * POINT_PERIOD_NS
        lines = (self.table_index + indices) % 4
        intensity = np.rint(reflectivity[indices] * 150).astype(int)
        self.points.extend(CustomPoint(x=x, y=y, z=z, offset_time=offset, line=line,
                                       reflectivity=value)
                           for (x, y, z), offset, line, value in zip(
                               xyz.tolist(), offsets.tolist(), lines.tolist(), intensity.tolist()))
        self.table_index = end % len(self.rays)
        self.slot += self.rays_per_step
        if self.slot == FRAME_POINTS:
            if self.points:
                sec, nanosec = divmod(self.timebase, 1_000_000_000)
                self.publisher.publish(CustomMsg(
                    header=Header(stamp=Time(sec=sec, nanosec=nanosec), frame_id=LIDAR_FRAME),
                    timebase=self.timebase, point_num=len(self.points), points=self.points))
            self.points = []
            self.slot = 0
