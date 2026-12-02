#!/usr/bin/env python3
"""Crop the 360 deg LiDAR cloud to a forward sector, so that the map holds what the camera sees.

The angles are those of the planner's kLidar model (horizontal atan2(y, x), vertical
asin(z / r)). The original cloud stays available to other nodes.
"""

import numpy as np
import perception_utils as Perc
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2


class CropCloud(Node):
    """Republish the points of /rmf_owl/lidar/points inside fov_rad (horizontal, vertical)."""

    def __init__(self) -> None:
        super().__init__("crop_cloud")
        self.fov_rad = self.declare_parameter("fov_rad", [2.0 * np.pi, np.pi]).value
        self.pub = self.create_publisher(PointCloud2, "/omniplanner_cmu/lidar_cropped", 10)
        self.create_subscription(PointCloud2, "/rmf_owl/lidar/points", self.on_cloud,
                                 qos_profile_sensor_data)

    def on_cloud(self, msg: PointCloud2) -> None:
        """Keep whole point records, so every field survives."""
        count = msg.width * msg.height
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(count, msg.point_step)
        offsets = {f.name: f.offset for f in msg.fields}
        xyz = np.stack([raw[:, offsets[k]:offsets[k] + 4].copy().view(np.float32)[:, 0]
                        for k in "xyz"], axis=1)
        kept = raw[Perc.in_sector(xyz, self.fov_rad[0], self.fov_rad[1])]

        out = PointCloud2(header=msg.header, height=1, width=len(kept), fields=msg.fields,
                          is_bigendian=msg.is_bigendian, point_step=msg.point_step,
                          row_step=len(kept) * msg.point_step, is_dense=True)
        out.data = kept.tobytes()
        self.pub.publish(out)


def main() -> None:
    rclpy.init()
    node = CropCloud()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
