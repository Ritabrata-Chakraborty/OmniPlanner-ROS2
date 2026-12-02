#!/usr/bin/env python3
"""Measure explored free volume from voxblox's tsdf_map_out; evaluation only, not planner logic.

Mirrors MapManagerVoxblox::getFreeVolume of the ROS 2 port snapshot: a voxel is free when its
weight is at least 1e-6 and its TSDF distance exceeds occupancy_distance_voxelsize_factor *
voxel_size + 1e-6 (float32, as in voxblox). Volume = free voxels * voxel_size^3.
"""

import rclpy
import tsdf_layer as Tsdf
from rclpy.node import Node
from std_msgs.msg import Float64
from voxblox_msgs.msg import Layer


class ExploredVolume(Node):
    """Accumulate per-block free-voxel counts from incremental TSDF layer messages."""

    def __init__(self) -> None:
        super().__init__("explored_volume")
        self.factor = self.declare_parameter("occupancy_distance_voxelsize_factor", 1.0).value
        self.free_by_block: dict[tuple[int, int, int], int] = {}
        self.voxel_size_m = 0.0
        self.publisher = self.create_publisher(Float64, "/omniplanner_cmu/explored_volume_m3", 1)
        self.create_subscription(Layer, "/gbplanner_node/tsdf_map_out", self.on_layer, 5)

    def count_free(self, data: list[int], voxel_size_m: float) -> int:
        """Count free voxels in one block; data is (distance, weight, color) uint32 triplets."""
        distance, weight = Tsdf.unpack_block(data)
        threshold = Tsdf.occupancy_threshold(self.factor, voxel_size_m)
        return int(Tsdf.is_free(distance, weight, threshold).sum())

    def on_layer(self, msg: Layer) -> None:
        """Apply an update/reset message and publish the current free volume."""
        if msg.action == Tsdf.ACTION_RESET:
            self.free_by_block.clear()

        self.voxel_size_m = msg.voxel_size

        for block in msg.blocks:
            key = (block.x_index, block.y_index, block.z_index)
            self.free_by_block[key] = self.count_free(block.data, msg.voxel_size)

        volume = Float64()
        volume.data = float(sum(self.free_by_block.values())) * self.voxel_size_m**3
        self.publisher.publish(volume)


def main() -> None:
    rclpy.init()
    node = ExploredVolume()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
