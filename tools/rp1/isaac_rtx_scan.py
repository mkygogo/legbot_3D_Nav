"""Assemble navigation scans from RTX render packets in Isaac Sim 5.1."""

from array import array

import numpy as np
from sensor_msgs.msg import PointCloud2, PointField


class RtxNavigationScan:
    """Align each cached packet to the simulated LiDAR pose at publication."""

    def __init__(self, replicator, product, node, topic, frame, qos):
        self.product = product
        self.annotator = replicator.AnnotatorRegistry.get_annotator("IsaacCreateRTXLidarScanBuffer")
        self.annotator.initialize(enablePerFrameOutput=True, outputTimestamp=True)
        self.annotator.attach([product])
        self.publisher = node.create_publisher(PointCloud2, topic, qos)
        self.frame = frame
        self.fields = [
            PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
            for i, name in enumerate(("x", "y", "z", "intensity"))
        ]
        self.packets = []
        self.last_capture = -1
        self.last_publish = 0

    def update(self, stamp, world_to_lidar):
        sample = self.annotator.get_data()
        if sample and np.size(sample.get("timestamp", [])) and np.size(sample.get("data", [])):
            capture = int(np.asarray(sample["timestamp"]).max())
            if capture > self.last_capture:
                self.last_capture = capture
                lidar_to_world = np.asarray(sample["info"]["transform"]).reshape(4, 4)
                xyz = np.asarray(sample["data"]).reshape(-1, 3)
                xyz = xyz[::max(1, len(xyz) // 2500)]
                range_squared = np.einsum("ij,ij->i", xyz, xyz)
                xyz = xyz[np.isfinite(range_squared) & (range_squared > .45**2)
                          & (range_squared < 30.0**2)]
                if len(xyz):
                    self.packets.append(xyz @ lidar_to_world[:3, :3] + lidar_to_world[3, :3])

        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if stamp_ns - self.last_publish < 100_000_000 or not self.packets:
            return False
        points = np.concatenate(self.packets)
        inverse = np.asarray(world_to_lidar)
        # The generic FAST-LIO input expects an intensity field. This scan uses XYZ.
        packed = np.zeros((len(points), 4), dtype="<f4")
        packed[:, :3] = points @ inverse[:3, :3] + inverse[3, :3]
        cloud = PointCloud2(
            height=1, width=len(packed), fields=self.fields, point_step=16,
            row_step=packed.nbytes, is_dense=True, data=array("B", packed.tobytes()),
        )
        cloud.header.stamp = stamp
        cloud.header.frame_id = self.frame
        self.publisher.publish(cloud)
        self.packets.clear()
        self.last_publish = stamp_ns
        return True

    def close(self):
        self.annotator.detach([self.product])
