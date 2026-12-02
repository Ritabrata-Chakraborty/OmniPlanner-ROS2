#!/usr/bin/env python3
"""Project voxblox's TSDF layer into a 2D bird's-eye-view occupancy grid and an annotated image.

Evaluation/visualisation only. Cell = occupied if any occupied voxel in the height band projects
onto it, else free if any free voxel does, else unknown. Voxel classes follow explored_volume_node.
"""

import cv2
import numpy as np
import perception_utils as Perc
import rclpy
import tsdf_layer as Tsdf
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import ColorRGBA, Float64MultiArray
from visualization_msgs.msg import Marker
from voxblox_msgs.msg import Layer

UNKNOWN_RGB = (128, 128, 128)
FREE_RGB = (255, 255, 255)
OCCUPIED_RGB = (0, 0, 0)
TRAIL_RGB = (0, 0, 255)
ROBOT_RGB = (255, 0, 0)
GRID_RGB = (60, 90, 220)
GRID_SPACING_M = 10.0
REQUESTED_RGB = (255, 255, 0)
APPLIED_RGB = (0, 255, 0)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class BevMap(Node):
    """Keep per-block 2D footprints of the TSDF layer and publish the merged grid at 1 Hz."""

    def __init__(self) -> None:
        super().__init__("bev_map")
        extent = self.declare_parameter("extent_m", [0.0, 0.0, 0.0, 0.0]).value
        self.res_m = self.declare_parameter("resolution_m", 0.1).value
        self.z_band_m = self.declare_parameter("z_band_m", [0.0, 0.0]).value
        self.color_z_max_m = self.declare_parameter("color_z_max_m", 1.0).value
        self.factor = self.declare_parameter("occupancy_distance_voxelsize_factor", 1.0).value
        odometry_topic = self.declare_parameter("odometry_topic", "/rmf_owl/odometry").value
        self.x_min_m, self.y_min_m, x_max_m, y_max_m = extent
        self.width = round((x_max_m - self.x_min_m) / self.res_m)
        self.height = round((y_max_m - self.y_min_m) / self.res_m)

        if self.width <= 0 or self.height <= 0 or self.z_band_m[0] >= self.z_band_m[1]:
            raise ValueError(f"invalid BEV parameters: extent {extent}, band {self.z_band_m}")

        # Flat grid indices (iy * width + ix) per block, for occupied and free voxels.
        self.occupied_by_block: dict[tuple[int, int, int], np.ndarray] = {}
        self.free_by_block: dict[tuple[int, int, int], np.ndarray] = {}
        self.trail: list[tuple[float, float]] = []
        self.pose: tuple[float, float, float] | None = None
        self.rects_px: list[float] | None = None
        # Running per-cell RGB sums of coloured LiDAR points (flat index iy * width + ix).
        self.color_sum = np.zeros((self.width * self.height, 3), dtype=np.float64)
        self.color_count = np.zeros(self.width * self.height, dtype=np.int64)

        self.create_subscription(Layer, "/gbplanner_node/tsdf_map_out", self.on_layer, 5)
        self.create_subscription(Odometry, odometry_topic, self.on_odometry,
                                 qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/omniplanner_cmu/colored_points", self.on_colored,
                                 qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, "/omniplanner_cmu/explore_rect",
                                 self.on_rects, LATCHED)
        self.grid_pub = self.create_publisher(OccupancyGrid, "/omniplanner_cmu/occupancy_grid",
                                              LATCHED)
        self.image_pub = self.create_publisher(Image, "/omniplanner_cmu/bev_image", 1)
        self.llm_pub = self.create_publisher(Image, "/omniplanner_cmu/bev_llm_image", 1)
        self.rect_marker_pub = self.create_publisher(
            Marker, "/omniplanner_cmu/explore_rect_marker", LATCHED)
        self.create_timer(1.0, self.publish)

    def cells_of(self, block: tuple[int, int, int], data: list[int], vps: int,
                 voxel_size_m: float) -> tuple[np.ndarray, np.ndarray]:
        """Return flat grid cells covered by the block's occupied and by its free voxels."""
        distance, weight = Tsdf.unpack_block(data)
        threshold = Tsdf.occupancy_threshold(self.factor, voxel_size_m)
        centers = Tsdf.voxel_centers(block, vps, voxel_size_m)
        is_in_band = (centers[:, 2] >= self.z_band_m[0]) & (centers[:, 2] <= self.z_band_m[1])
        occupied = Tsdf.is_occupied(distance, weight, threshold) & is_in_band
        free = Tsdf.is_free(distance, weight, threshold) & is_in_band
        return (self.footprint(centers[occupied], voxel_size_m),
                self.footprint(centers[free], voxel_size_m))

    def footprint(self, centers: np.ndarray, voxel_size_m: float) -> np.ndarray:
        """Flat indices of all grid cells under square voxels given their centres."""
        if len(centers) == 0:
            return np.empty(0, dtype=np.int64)

        count = max(1, round(voxel_size_m / self.res_m))
        step_x, step_y = np.meshgrid(np.arange(count), np.arange(count))
        ix0 = np.rint((centers[:, 0] - 0.5 * voxel_size_m - self.x_min_m) / self.res_m)
        iy0 = np.rint((centers[:, 1] - 0.5 * voxel_size_m - self.y_min_m) / self.res_m)
        ix = ix0[:, None] + step_x.ravel()[None, :]
        iy = iy0[:, None] + step_y.ravel()[None, :]
        ix = ix.astype(np.int64).ravel()
        iy = iy.astype(np.int64).ravel()
        is_inside = (ix >= 0) & (ix < self.width) & (iy >= 0) & (iy < self.height)
        return np.unique(iy[is_inside] * self.width + ix[is_inside])

    def on_layer(self, msg: Layer) -> None:
        """Apply an update/reset message to the per-block footprints."""
        if msg.action == Tsdf.ACTION_RESET:
            self.occupied_by_block.clear()
            self.free_by_block.clear()

        for block in msg.blocks:
            key = (block.x_index, block.y_index, block.z_index)
            occupied, free = self.cells_of(key, block.data, msg.voxels_per_side, msg.voxel_size)
            self.occupied_by_block[key] = occupied
            self.free_by_block[key] = free

    def on_odometry(self, msg: Odometry) -> None:
        """Store the pose and extend the trail by moves of at least one cell."""
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, float(yaw))

        last = self.trail[-1] if self.trail else None

        if last is None or np.hypot(p.x - last[0], p.y - last[1]) >= self.res_m:
            self.trail.append((p.x, p.y))

    def on_colored(self, msg: PointCloud2) -> None:
        """Add the colour of points at or below color_z_max_m to their BEV cell's running mean."""
        records = np.frombuffer(bytes(msg.data), dtype=Perc.COLORED_DTYPE)
        records = records[records["z"] <= self.color_z_max_m]
        ix = np.floor((records["x"] - self.x_min_m) / self.res_m).astype(np.int64)
        iy = np.floor((records["y"] - self.y_min_m) / self.res_m).astype(np.int64)
        is_inside = (ix >= 0) & (ix < self.width) & (iy >= 0) & (iy < self.height)
        cells = iy[is_inside] * self.width + ix[is_inside]
        Perc.update_color_mean(self.color_sum, self.color_count, cells,
                               Perc.unpack_rgb(records["rgb"][is_inside]))

    def on_rects(self, msg: Float64MultiArray) -> None:
        """Store [requested x1,y1,x2,y2, applied x1,y1,x2,y2] in image px; draw them in 3D."""
        self.rects_px = list(msg.data)
        if len(self.rects_px) == 8:
            self.rect_marker_pub.publish(self.rect_marker())

    def to_world(self, u_px: float, v_px: float) -> tuple[float, float]:
        """Inverse of to_px: image px (u right, v down) to world x, y [m]."""
        y_max_m = self.y_min_m + self.height * self.res_m
        return self.x_min_m + u_px * self.res_m, y_max_m - v_px * self.res_m

    def rect_marker(self) -> Marker:
        """Wireframe boxes over the BEV height band: applied rect green, requested yellow."""
        marker = Marker()
        marker.header.frame_id = "world"
        marker.ns = "explore_rect"
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.15
        boxes = [(self.rects_px[4:], APPLIED_RGB)]
        if self.rects_px[:4] != self.rects_px[4:]:
            boxes.append((self.rects_px[:4], REQUESTED_RGB))
        z_low, z_high = self.z_band_m
        for (x1, y1, x2, y2), rgb in boxes:
            (xa, ya), (xb, yb) = self.to_world(x1, y1), self.to_world(x2, y2)
            corners = [(xa, ya), (xb, ya), (xb, yb), (xa, yb)]
            color = ColorRGBA(r=rgb[0] / 255, g=rgb[1] / 255, b=rgb[2] / 255, a=1.0)
            for z in (z_low, z_high):
                for i in range(4):
                    for x, y in (corners[i], corners[(i + 1) % 4]):
                        marker.points.append(Point(x=float(x), y=float(y), z=float(z)))
                        marker.colors.append(color)
            for x, y in corners:
                for z in (z_low, z_high):
                    marker.points.append(Point(x=float(x), y=float(y), z=float(z)))
                    marker.colors.append(color)
        return marker

    def merged_grid(self) -> np.ndarray:
        """Return the (height, width) int8 grid: -1 unknown, 0 free, 100 occupied (row 0 = ymin)."""
        grid = np.full(self.width * self.height, -1, dtype=np.int8)

        for cells in self.free_by_block.values():
            grid[cells] = 0

        for cells in self.occupied_by_block.values():
            grid[cells] = 100
        return grid.reshape(self.height, self.width)

    def to_px(self, x_m: float, y_m: float) -> tuple[int, int]:
        """World (x, y) to image (u, v), rounded for drawing."""
        y_max_m = self.y_min_m + self.height * self.res_m
        return (round((x_m - self.x_min_m) / self.res_m), round((y_max_m - y_m) / self.res_m))

    def render(self, grid: np.ndarray) -> np.ndarray:
        """Draw the grid (north-up image) with trail, robot and rectangles; returns rgb8."""
        flipped = grid[::-1]
        image = np.empty((self.height, self.width, 3), dtype=np.uint8)
        image[:] = UNKNOWN_RGB
        colors = Perc.mean_color(self.color_sum, self.color_count, FREE_RGB)
        colors = colors.reshape(self.height, self.width, 3)[::-1]
        image[flipped == 0] = colors[flipped == 0]
        image[flipped == 100] = OCCUPIED_RGB

        if len(self.trail) > 1:
            points = np.array([self.to_px(*p) for p in self.trail], dtype=np.int32)
            cv2.polylines(image, [points], False, TRAIL_RGB, 2)

        if self.rects_px is not None and len(self.rects_px) == 8:
            for values, color in ((self.rects_px[:4], REQUESTED_RGB),
                                  (self.rects_px[4:], APPLIED_RGB)):
                x1, y1, x2, y2 = (round(v) for v in values)
                cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)

        if self.pose is not None:
            u, v = self.to_px(self.pose[0], self.pose[1])
            tip = (round(u + 18 * np.cos(self.pose[2])), round(v - 18 * np.sin(self.pose[2])))
            cv2.line(image, (u, v), tip, ROBOT_RGB, 2)
            cv2.circle(image, (u, v), 6, ROBOT_RGB, -1)
        return image

    @staticmethod
    def grid_ticks(low_m: float, high_m: float) -> list[int]:
        """Multiples of GRID_SPACING_M inside [low_m, high_m)."""
        step = int(GRID_SPACING_M)
        return list(range(int(np.ceil(low_m / step)) * step, int(np.ceil(high_m)), step))

    def annotate_for_llm(self, image: np.ndarray) -> np.ndarray:
        """Copy of the BEV with a labelled metre grid every 10 m and a north marker."""
        out = image.copy()
        x_max_m = self.x_min_m + self.width * self.res_m
        y_max_m = self.y_min_m + self.height * self.res_m
        font = cv2.FONT_HERSHEY_SIMPLEX
        layer = out.copy()

        xs = self.grid_ticks(self.x_min_m, x_max_m)
        ys = self.grid_ticks(self.y_min_m, y_max_m)

        for x in xs:
            u, _ = self.to_px(x, 0.0)
            cv2.line(layer, (u, 0), (u, self.height - 1), GRID_RGB, 1)

        for y in ys:
            _, v = self.to_px(0.0, y)
            cv2.line(layer, (0, v), (self.width - 1, v), GRID_RGB, 1)

        out = cv2.addWeighted(layer, 0.45, out, 0.55, 0)

        for x in xs:
            u, _ = self.to_px(x, 0.0)
            cv2.putText(out, f"{x}", (u + 2, 14), font, 0.5, GRID_RGB, 1, cv2.LINE_AA)
            cv2.putText(out, f"{x}", (u + 2, self.height - 5), font, 0.5, GRID_RGB, 1,
                        cv2.LINE_AA)

        for y in ys:
            _, v = self.to_px(0.0, y)
            cv2.putText(out, f"{y}", (3, v - 3), font, 0.5, GRID_RGB, 1, cv2.LINE_AA)

        cv2.putText(out, "x east (m)", (self.width - 200, 44), font, 0.55, GRID_RGB, 1,
                    cv2.LINE_AA)
        cv2.putText(out, "y north (m)", (6, 44), font, 0.55, GRID_RGB, 1, cv2.LINE_AA)
        cv2.arrowedLine(out, (self.width - 40, 90), (self.width - 40, 45), (0, 0, 0), 3,
                        cv2.LINE_AA, tipLength=0.3)
        cv2.putText(out, "N", (self.width - 52, 38), font, 0.8, (0, 0, 0), 2, cv2.LINE_AA)
        return out

    def publish(self) -> None:
        """Publish the occupancy grid and the annotated image."""
        stamp = self.get_clock().now().to_msg()
        grid = self.merged_grid()

        occupancy = OccupancyGrid()
        occupancy.header.stamp = stamp
        occupancy.header.frame_id = "world"
        occupancy.info.resolution = float(self.res_m)
        occupancy.info.width = self.width
        occupancy.info.height = self.height
        occupancy.info.origin.position.x = float(self.x_min_m)
        occupancy.info.origin.position.y = float(self.y_min_m)
        occupancy.info.origin.orientation.w = 1.0
        occupancy.data = grid.ravel().tolist()
        self.grid_pub.publish(occupancy)

        rendered = self.render(grid)

        for publisher, pixels in ((self.image_pub, rendered),
                                  (self.llm_pub, self.annotate_for_llm(rendered))):
            image = Image()
            image.header.stamp = stamp
            image.header.frame_id = "world"
            image.height = self.height
            image.width = self.width
            image.encoding = "rgb8"
            image.step = self.width * 3
            image.data = pixels.tobytes()
            publisher.publish(image)


def main() -> None:
    rclpy.init()
    node = BevMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
