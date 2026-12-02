"""Box detection core (no ROS): HSV colour masks, 3D clustering, tracking, box-likeness."""

import cv2
import numpy as np
from scipy import ndimage

# OpenCV HSV (H 0..179), tuned on rendered front-camera frames (docs/CHANGES_FROM_UPSTREAM.md).
# colour -> list of (low, high) HSV triples; red wraps around hue 0.
HSV_RANGES = {
    "red": [((0, 150, 30), (7, 255, 255)), ((172, 150, 30), (179, 255, 255))],
    "orange": [((8, 150, 40), (23, 255, 255))],
    "yellow": [((24, 150, 50), (38, 255, 255))],
    "green": [((40, 120, 25), (85, 255, 255))],
    "blue": [((100, 150, 25), (130, 255, 255))],
    "purple": [((135, 120, 25), (165, 255, 255))],
    "gray": [((0, 0, 35), (179, 35, 105))],
}
COLORS = tuple(HSV_RANGES)
ERODE_PX = 2  # shrink masks so boundary pixels do not colour background LiDAR points
CLUSTER_CELL_M = 0.25  # horizontal cell for grouping masked points into objects
MIN_CLUSTER_POINTS = 5
MAX_CLUSTER_EXTENT_M = 1.5  # larger blobs are walls/floor/furniture, not a box
MIN_ABOVE_FLOOR_M = 0.08  # points lower than this are floor returns
MAX_ABOVE_FLOOR_M = 0.95
TOP_RANGE_M = (0.45, 0.75)  # accepted box top height above the floor
MAX_STORED_POINTS = 4000
MIN_FRAMES = 3  # a track must be seen in this many LiDAR frames


def color_masks(rgb: np.ndarray) -> dict[str, np.ndarray]:
    """Boolean mask per colour for an RGB image."""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    kernel = np.ones((2 * ERODE_PX + 1, 2 * ERODE_PX + 1), np.uint8)
    out = {}

    for name, ranges in HSV_RANGES.items():
        mask = np.zeros(hsv.shape[:2], np.uint8)

        for low, high in ranges:
            mask |= cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))

        out[name] = cv2.erode(mask, kernel).astype(bool)
    return out


def cluster_xy(xy: np.ndarray) -> list[np.ndarray]:
    """Index arrays of horizontally connected groups (grid cells, 8-connected)."""
    if len(xy) == 0:
        return []

    cell = np.floor(xy / CLUSTER_CELL_M).astype(np.int64)
    cell -= cell.min(axis=0)
    grid = np.zeros(cell.max(axis=0) + 3, dtype=bool)
    grid[cell[:, 0] + 1, cell[:, 1] + 1] = True
    labels, count = ndimage.label(grid, structure=np.ones((3, 3)))
    point_label = labels[cell[:, 0] + 1, cell[:, 1] + 1]
    return [np.nonzero(point_label == k)[0] for k in range(1, count + 1)]


def filter_height(points: np.ndarray, floor_z_m: float) -> np.ndarray:
    """Keep points between floor + MIN_ABOVE_FLOOR_M and floor + MAX_ABOVE_FLOOR_M."""
    z = points[:, 2] - floor_z_m
    return points[(z >= MIN_ABOVE_FLOOR_M) & (z <= MAX_ABOVE_FLOOR_M)]


class Track:
    """Accumulated LiDAR points of one candidate box of one colour."""

    def __init__(self, color: str, t_s: float, prior_size_m: float) -> None:
        self.color = color
        self.first_seen_s = t_s
        self.prior_size_m = prior_size_m
        self.points = np.empty((0, 3), dtype=np.float32)
        self.support = 0
        self.frames = 0
        self.observer_sum = np.zeros(2)
        self.observer_count = 0
        self.name = ""

    def add(self, points: np.ndarray, observer_xy: np.ndarray) -> None:
        """Merge points seen from observer_xy; thin the store on 5 cm voxels when it grows."""
        self.support += len(points)
        self.frames += 1
        self.observer_sum += observer_xy
        self.observer_count += 1
        self.points = np.concatenate([self.points, points.astype(np.float32)])

        if len(self.points) > MAX_STORED_POINTS:
            _, keep = np.unique(np.floor(self.points / 0.05).astype(np.int64), axis=0,
                                return_index=True)
            self.points = self.points[keep]

    def estimate(self, floor_z_m: float) -> dict:
        """Centre, size and top height from robust percentiles of the accumulated points."""
        p = self.points
        lo = np.percentile(p[:, :2], 3, axis=0)
        hi = np.percentile(p[:, :2], 97, axis=0)
        extent = hi - lo
        centre = 0.5 * (lo + hi)
        observer = self.observer_sum / max(self.observer_count, 1)

        # A face seen from one side is thinner than the box: the centre lies half the missing
        # depth further from the observer along that axis.
        for axis in range(2):
            missing = self.prior_size_m - extent[axis]

            if missing > 0.12 and extent[axis] < 0.75 * self.prior_size_m:
                sign = np.sign(centre[axis] - observer[axis]) or 1.0
                centre[axis] += sign * 0.5 * missing
                extent[axis] = self.prior_size_m

        top = float(np.percentile(p[:, 2], 98))
        return {"x": float(centre[0]), "y": float(centre[1]), "z": 0.5 * (top + floor_z_m),
                "size_m": float(extent.max()), "top_above_floor_m": top - floor_z_m,
                "extent_xy_m": extent}

    def is_box_like(self, floor_z_m: float, min_support: int) -> bool:
        """Enough support, a top 0.45-0.75 m above the floor and a compact footprint."""
        if self.support < min_support or len(self.points) < 10 or self.frames < MIN_FRAMES:
            return False

        est = self.estimate(floor_z_m)
        return (TOP_RANGE_M[0] <= est["top_above_floor_m"] <= TOP_RANGE_M[1]
                and est["extent_xy_m"].max() <= 1.1 and est["extent_xy_m"].max() >= 0.25)


class BoxTracker:
    """Associate per-frame clusters to tracks by colour and distance; report box-like tracks."""

    def __init__(self, floor_z_m: float, min_support: int, match_dist_m: float,
                 prior_size_m: float) -> None:
        self.floor_z_m = floor_z_m
        self.min_support = min_support
        self.match_dist_m = match_dist_m
        self.prior_size_m = prior_size_m
        self.tracks: list[Track] = []
        self.name_count: dict[str, int] = {}

    def update(self, color: str, points: np.ndarray, observer_xy: np.ndarray, t_s: float) -> None:
        """Cluster this frame's masked points of one colour and merge them into tracks."""
        points = filter_height(points, self.floor_z_m)

        for index in cluster_xy(points[:, :2]):
            if len(index) < MIN_CLUSTER_POINTS:
                continue

            cluster = points[index]
            extent = np.ptp(cluster[:, :2], axis=0)

            if extent.max() > MAX_CLUSTER_EXTENT_M:
                continue

            centre = cluster[:, :2].mean(axis=0)
            best, best_dist = None, self.match_dist_m

            for track in self.tracks:
                if track.color != color:
                    continue

                dist = float(np.linalg.norm(track.points[:, :2].mean(axis=0) - centre))

                if dist < best_dist:
                    best, best_dist = track, dist

            if best is None:
                best = Track(color, t_s, self.prior_size_m)
                self.tracks.append(best)

            best.add(cluster, observer_xy)

    def detections(self) -> list[dict]:
        """Box-like tracks as dicts (names assigned in order of first acceptance)."""
        out = []

        for track in sorted(self.tracks, key=lambda t: t.first_seen_s):
            if not track.is_box_like(self.floor_z_m, self.min_support):
                continue

            if not track.name:
                self.name_count[track.color] = self.name_count.get(track.color, 0) + 1
                track.name = f"{track.color}_box_{self.name_count[track.color]}"

            est = track.estimate(self.floor_z_m)
            out.append({
                "name": track.name, "color": track.color,
                "x": round(est["x"], 3), "y": round(est["y"], 3), "z": round(est["z"], 3),
                "size_m": round(est["size_m"], 3), "lidar_support_points": int(track.support),
                "confidence": round(min(1.0, track.support / (4.0 * self.min_support)), 2),
                "first_seen_s": round(track.first_seen_s, 2),
            })
        return out
