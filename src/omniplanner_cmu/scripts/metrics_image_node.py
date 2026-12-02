#!/usr/bin/env python3
"""Render explored volume, travelled distance and planner time as an rgb8 image for RViz."""

import matplotlib

matplotlib.use("Agg")

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from matplotlib.backends.backend_agg import FigureCanvasAgg  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402
from std_msgs.msg import Float32MultiArray, Float64  # noqa: E402

# A jump above this between two odometry messages is a reset, not motion.
MAX_STEP_M = 5.0


class MetricsImage(Node):
    """Accumulate (sim time, value) series and publish a three-panel plot at 1 Hz."""

    def __init__(self) -> None:
        super().__init__("metrics_image")
        odometry_topic = self.declare_parameter("odometry_topic", "/rmf_owl/odometry").value
        self.start_s: float | None = None
        self.volume: list[tuple[float, float]] = []
        self.distance: list[tuple[float, float]] = []
        self.planner_ms: list[tuple[float, float]] = []
        self.last_position: np.ndarray | None = None

        self.create_subscription(Odometry, odometry_topic, self.on_odometry,
                                 qos_profile_sensor_data)
        self.create_subscription(Float64, "/omniplanner_cmu/explored_volume_m3", self.on_volume, 10)
        self.create_subscription(Float32MultiArray, "/gbp_time_log", self.on_planner_time, 10)
        self.image_pub = self.create_publisher(Image, "/omniplanner_cmu/metrics_image", 1)

        self.figure = Figure(figsize=(6.4, 6.0), dpi=100)
        self.canvas = FigureCanvasAgg(self.figure)
        self.axes = self.figure.subplots(3, 1, sharex=True)
        self.figure.subplots_adjust(left=0.16, right=0.97, top=0.95, bottom=0.09, hspace=0.12)
        self.create_timer(1.0, self.render)

    def now_s(self) -> float:
        """Sim seconds since the first message that needed a time."""
        now = self.get_clock().now().nanoseconds * 1e-9

        if self.start_s is None:
            self.start_s = now
        return now - self.start_s

    def on_odometry(self, msg: Odometry) -> None:
        """Integrate the travelled distance, ignoring reset jumps."""
        p = msg.pose.pose.position
        position = np.array([p.x, p.y, p.z])
        total = self.distance[-1][1] if self.distance else 0.0

        if self.last_position is not None:
            step = float(np.linalg.norm(position - self.last_position))
            total += step if step < MAX_STEP_M else 0.0

        self.distance.append((self.now_s(), total))
        self.last_position = position

    def on_volume(self, msg: Float64) -> None:
        self.volume.append((self.now_s(), msg.data))

    def on_planner_time(self, msg: Float32MultiArray) -> None:
        """gbp_time_log holds four phase times in ms (graph, gain, shortest path, evaluation)."""
        self.planner_ms.append((self.now_s(), float(sum(msg.data))))

    def render(self) -> None:
        """Redraw the three panels and publish the canvas as rgb8."""
        panels = ((self.volume, "Explored\nvolume (m$^3$)", "tab:blue"),
                  (self.distance, "Travelled\ndistance (m)", "tab:green"),
                  (self.planner_ms, "Planner time\nper call (ms)", "tab:red"))

        for axis, (series, label, color) in zip(self.axes, panels):
            axis.clear()

            if series:
                t, v = zip(*series)
                axis.plot(t, v, color=color, lw=1.5, marker="." if axis is self.axes[2] else None,
                          ms=3)

            axis.set_ylabel(label, fontsize=9)
            axis.grid(alpha=0.3)

        self.axes[2].set_xlabel("Sim time (s)", fontsize=9)
        self.canvas.draw()
        rgba = np.asarray(self.canvas.buffer_rgba())

        image = Image()
        image.header.stamp = self.get_clock().now().to_msg()
        image.height, image.width = rgba.shape[:2]
        image.encoding = "rgb8"
        image.step = image.width * 3
        image.data = np.ascontiguousarray(rgba[:, :, :3]).tobytes()
        self.image_pub.publish(image)


def main() -> None:
    rclpy.init()
    node = MetricsImage()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
