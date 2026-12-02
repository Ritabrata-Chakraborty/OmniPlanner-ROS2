#!/usr/bin/env python3
"""Detect coloured boxes from /image HSV masks and coloured LiDAR points; publish JSON.

Subscribes /omniplanner_cmu/colored_points (world frame, with per-point pixel u/v) and /image.
Publishes std_msgs/String JSON on /omniplanner_spine/detections: a list of
{name, color, x, y, z, size_m, lidar_support_points, confidence, first_seen_s} in the world
frame (box centre, metres; first_seen_s in sim time).
"""

import json
from collections import deque
from pathlib import Path

import box_detection as Det
import cv2
import numpy as np
import perception_utils as Perc
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import String

SCALE = 2  # masks are computed at half resolution
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class BoxDetector(Node):
    """HSV + LiDAR box detector with colour/distance association."""

    def __init__(self) -> None:
        super().__init__("box_detector")
        self.sync_s = self.declare_parameter("sync_s", 0.1).value
        floor_z_m = self.declare_parameter("floor_z_m", -0.006).value
        min_support = self.declare_parameter("min_support_points", 30).value
        match_dist_m = self.declare_parameter("match_dist_m", 1.0).value
        size_m = self.declare_parameter("box_size_prior_m", 0.6).value
        self.debug_dir = self.declare_parameter("debug_dir", "").value
        odometry_topic = self.declare_parameter("odometry_topic", "/rmf_owl/odometry").value
        self.tracker = Det.BoxTracker(floor_z_m, min_support, match_dist_m, size_m)
        self.images: deque = deque(maxlen=6)  # (stamp_s, rgb at half resolution)
        self.observer = np.zeros(2)
        self.last_debug_s = -1e9
        self.create_subscription(Image, "/image", self.on_image, qos_profile_sensor_data)
        self.create_subscription(Odometry, odometry_topic, self.on_odometry,
                                 qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/omniplanner_cmu/colored_points", self.on_cloud,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(String, "/omniplanner_spine/detections", LATCHED)
        self.create_timer(1.0, self.publish)

        if self.debug_dir:
            Path(self.debug_dir).mkdir(parents=True, exist_ok=True)

    def on_odometry(self, msg: Odometry) -> None:
        """Remember the robot position (the side boxes are seen from)."""
        p = msg.pose.pose.position
        self.observer = np.array([p.x, p.y])

    def on_image(self, msg: Image) -> None:
        """Store a half-resolution RGB copy with its stamp."""
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        rgb = raw[:, :, ::-1] if msg.encoding == "bgr8" else raw
        small = cv2.resize(rgb, (msg.width // SCALE, msg.height // SCALE),
                           interpolation=cv2.INTER_AREA)
        self.images.append((Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, small))

    def on_cloud(self, msg: PointCloud2) -> None:
        """Mask the nearest image by colour and feed the masked LiDAR points to the tracker."""
        stamp_s = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        candidates = [item for item in self.images if abs(item[0] - stamp_s) <= self.sync_s]

        if not candidates:
            return

        _, image = min(candidates, key=lambda item: abs(item[0] - stamp_s))
        records = np.frombuffer(bytes(msg.data), dtype=Perc.COLORED_DTYPE)

        if len(records) == 0:
            return

        masks = Det.color_masks(image)
        xyz = np.stack([records["x"], records["y"], records["z"]], axis=1)
        col = np.clip(records["u"].astype(np.int64) // SCALE, 0, image.shape[1] - 1)
        row = np.clip(records["v"].astype(np.int64) // SCALE, 0, image.shape[0] - 1)

        for name, mask in masks.items():
            is_in_mask = mask[row, col]

            if is_in_mask.any():
                self.tracker.update(name, xyz[is_in_mask], self.observer, stamp_s)

        if self.debug_dir and stamp_s - self.last_debug_s > 3.0:
            self.save_debug(image, masks, stamp_s)

    def save_debug(self, image: np.ndarray, masks: dict, stamp_s: float) -> None:
        """Write the image with mask outlines when any colour mask is large enough."""
        total = {k: int(m.sum()) for k, m in masks.items() if k != "gray" and m.sum() > 150}

        if not total:
            return

        self.last_debug_s = stamp_s
        shown = image[:, :, ::-1].copy()

        for name, mask in masks.items():
            if name in total or (name == "gray" and mask.sum() > 150):
                contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL,
                                               cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(shown, contours, -1, (255, 255, 255), 1)

                if contours:
                    cv2.putText(shown, name, tuple(int(v) for v in contours[0][0, 0]),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

        cv2.imwrite(f"{self.debug_dir}/mask_{int(stamp_s)}.png", shown)
        cv2.imwrite(f"{self.debug_dir}/raw_{int(stamp_s)}.png", image[:, :, ::-1])

    def publish(self) -> None:
        """Publish the current detections as JSON."""
        self.pub.publish(String(data=json.dumps(self.tracker.detections())))

        if self.debug_dir:
            rows = [{"color": t.color, "name": t.name, "frames": t.frames, "support": t.support,
                     "min": t.points.min(axis=0).round(2).tolist(),
                     "max": t.points.max(axis=0).round(2).tolist()} for t in self.tracker.tracks]
            (Path(self.debug_dir) / "tracks.json").write_text(json.dumps(rows, indent=1))


def main() -> None:
    rclpy.init()
    node = BoxDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
