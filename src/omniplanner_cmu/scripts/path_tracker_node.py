#!/usr/bin/env python3
"""Follow the whole path PCI publishes; brake on the 360 deg LiDAR (replaces the port follower).

Publishes the body-frame velocity and the enable flag of gz MulticopterVelocityControl, and
/omniplanner_cmu/tracking [path_error_m, speed_mps, is_limited, nearest_obstacle_m] for the run log.
"""

from dataclasses import fields

import numpy as np
import path_tracking as Track
import perception_utils as Perc
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Float64MultiArray

CLOUD_STRIDE = 12  # every n-th LiDAR point is enough for braking
CLOUD_MAX_AGE_S = 1.0
STUCK_SPEED_MPS = 0.08


def yaw_of(q) -> float:
    """Yaw [rad] of a quaternion message."""
    return float(np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y ** 2 + q.z ** 2)))


def rotation_of(q) -> np.ndarray:
    """3x3 rotation matrix of a quaternion message."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class PathTrackerNode(Node):
    """Runs one control step per odometry message."""

    def __init__(self) -> None:
        super().__init__("path_tracker")
        limits = Track.Limits()
        for field in fields(limits):
            value = self.declare_parameter(field.name, float(getattr(limits, field.name))).value
            setattr(limits, field.name, value)

        self.tracker = Track.PathTracker(limits)
        self.position: np.ndarray | None = None
        self.rotation = np.eye(3)
        self.obstacles = np.empty((0, 3))  # world points of the last cloud
        self.cloud_s = -np.inf
        self.speed_mps = 0.0
        self.moving_s = 0.0

        self.create_subscription(Odometry, "odometry", self.on_odometry, qos_profile_sensor_data)
        self.create_subscription(Path, "path", self.on_path, 20)
        self.create_subscription(PointCloud2, "points", self.on_cloud, qos_profile_sensor_data)
        self.velocity_pub = self.create_publisher(Twist, "velocity", 1)
        self.enable_pub = self.create_publisher(Bool, "enable", 1)
        self.status_pub = self.create_publisher(Float64MultiArray, "/omniplanner_cmu/tracking", 10)
        self.create_timer(1.0, lambda: self.enable_pub.publish(Bool(data=True)))

    def now_s(self) -> float:
        """Node (sim) time [s]."""
        return self.get_clock().now().nanoseconds * 1e-9

    def nearest_m(self) -> float:
        """Distance to the nearest LiDAR point of the last cloud (NaN without one)."""
        if len(self.obstacles) == 0:
            return float("nan")
        return float(np.linalg.norm(self.obstacles - self.position, axis=1).min())

    def stop_m(self) -> float:
        """Obstacle distance to keep; reduced while stuck, so that a tight path is not blocked."""
        lim = self.tracker.lim

        if self.speed_mps > STUCK_SPEED_MPS or self.tracker.is_at_end:
            self.moving_s = self.now_s()
        return lim.stuck_stop_m if self.now_s() - self.moving_s > lim.stuck_s else lim.stop_m

    def on_path(self, msg: Path) -> None:
        """Hand a path (or PCI's moving target) to the tracker."""
        if self.position is None or not msg.poses:
            return

        points = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z]
                           for p in msg.poses])
        yaw = np.array([yaw_of(p.pose.orientation) for p in msg.poses])
        self.tracker.on_path(points, yaw, self.position)

    def on_cloud(self, msg: PointCloud2) -> None:
        """Keep nearby points in the world frame (the LiDAR is 5 cm above base_link)."""
        if self.position is None:
            return

        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, msg.point_step)[::CLOUD_STRIDE]
        offsets = {f.name: f.offset for f in msg.fields}
        xyz = Perc.cloud_xyz(raw.tobytes(), len(raw), 1, msg.point_step, offsets)
        is_near = np.linalg.norm(xyz, axis=1) < self.tracker.lim.guard_range_m
        xyz = xyz[is_near] + np.array([0.0, 0.0, 0.05])
        self.obstacles = xyz @ self.rotation.T + self.position
        self.cloud_s = self.now_s()

    def on_odometry(self, msg: Odometry) -> None:
        """One control step."""
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.position = np.array([p.x, p.y, p.z])
        self.rotation = rotation_of(q)
        v = msg.twist.twist.linear
        self.speed_mps = float(np.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2))
        command = Twist()

        if self.tracker.has_path:
            yaw = yaw_of(q)
            velocity, rate = self.tracker.command(self.position, yaw)
            is_limited = False

            if self.now_s() - self.cloud_s < CLOUD_MAX_AGE_S:
                velocity, is_limited = Track.guard(
                    velocity, self.obstacles - self.position, self.tracker.lim, self.stop_m())

            c, s = np.cos(yaw), np.sin(yaw)
            command.linear.x = float(c * velocity[0] + s * velocity[1])
            command.linear.y = float(-s * velocity[0] + c * velocity[1])
            command.linear.z = float(velocity[2])
            command.angular.z = rate
            self.status_pub.publish(Float64MultiArray(data=[
                self.tracker.cross_m, float(np.linalg.norm(velocity)), float(is_limited),
                self.nearest_m()]))

        self.velocity_pub.publish(command)


def main() -> None:
    rclpy.init()
    node = PathTrackerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
