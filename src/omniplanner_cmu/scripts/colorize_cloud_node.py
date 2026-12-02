#!/usr/bin/env python3
"""Colour LiDAR points with the nearest front-camera image and publish them in the world frame.

Subscribes /rmf_owl/lidar/points and /image; for each cloud, the image within sync_s is chosen,
points are moved to the camera pose at the image time through TF (laser_link -> world ->
base_link), projected with the pinhole model, and their pixel colour is sampled. Publishes
/omniplanner_cmu/colored_points (frame "world"; fields x y z rgb u v, u/v = pixel in /image).
"""

from collections import deque

import numpy as np
import perception_utils as Perc
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener


def matrix_of(transform) -> np.ndarray:
    """4x4 matrix of a geometry_msgs/TransformStamped."""
    t, q = transform.transform.translation, transform.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    rot = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    out = np.eye(4)
    out[:3, :3] = rot
    out[:3, 3] = (t.x, t.y, t.z)
    return out


class ColorizeCloud(Node):
    """Project each LiDAR cloud into the nearest camera image."""

    def __init__(self) -> None:
        super().__init__("colorize_cloud")
        self.sync_s = self.declare_parameter("sync_s", 0.1).value
        self.world_frame = self.declare_parameter("world_frame", "world").value
        self.base_frame = self.declare_parameter("base_frame", "rmf_owl/base_link").value
        self.images: deque = deque(maxlen=6)  # (stamp_s, rgb array)
        self.tf_buffer = Buffer(cache_time=Duration(seconds=20.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Image, "/image", self.on_image, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/rmf_owl/lidar/points", self.on_cloud,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(PointCloud2, "/omniplanner_cmu/colored_points", 2)

    def on_image(self, msg: Image) -> None:
        """Keep the decoded image with its stamp."""
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        rgb = raw[:, :, ::-1] if msg.encoding == "bgr8" else raw
        self.images.append((Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, rgb))

    def on_cloud(self, msg: PointCloud2) -> None:
        """Colour one cloud if an image is close enough in time."""
        stamp_s = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        candidates = [item for item in self.images if abs(item[0] - stamp_s) <= self.sync_s]

        if not candidates:
            return

        image_s, image = min(candidates, key=lambda item: abs(item[0] - stamp_s))
        offsets = {f.name: f.offset for f in msg.fields}
        points = Perc.cloud_xyz(bytes(msg.data), msg.width, msg.height, msg.point_step, offsets)

        try:
            to_world = matrix_of(self.tf_buffer.lookup_transform(
                self.world_frame, msg.header.frame_id, msg.header.stamp))
            to_base = matrix_of(self.tf_buffer.lookup_transform_full(
                self.base_frame, Time(nanoseconds=int(image_s * 1e9)), msg.header.frame_id,
                Time.from_msg(msg.header.stamp), self.world_frame))
        except TransformException as error:
            self.get_logger().warn(f"TF unavailable: {error}", throttle_duration_sec=5.0)
            return

        homogeneous = np.c_[points, np.ones(len(points), dtype=np.float32)]
        base = (homogeneous @ to_base.T)[:, :3]
        u, v, is_visible = Perc.project_to_image(base)
        world = (homogeneous @ to_world.T)[is_visible, :3].astype(np.float32)
        u, v = u[is_visible], v[is_visible]
        rgb = image[v.astype(np.int64), u.astype(np.int64)]
        records = Perc.make_colored_records(world, rgb, u, v)

        out = PointCloud2()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.world_frame
        out.height, out.width = 1, len(records)
        out.fields = [PointField(name=n, offset=o, datatype=t, count=1) for n, o, t in (
            ("x", 0, PointField.FLOAT32), ("y", 4, PointField.FLOAT32),
            ("z", 8, PointField.FLOAT32), ("rgb", 12, PointField.FLOAT32),
            ("u", 16, PointField.UINT16), ("v", 18, PointField.UINT16))]
        out.point_step = Perc.COLORED_DTYPE.itemsize
        out.row_step = out.point_step * out.width
        out.is_dense = True
        out.data = records.tobytes()
        self.pub.publish(out)


def main() -> None:
    rclpy.init()
    node = ColorizeCloud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
