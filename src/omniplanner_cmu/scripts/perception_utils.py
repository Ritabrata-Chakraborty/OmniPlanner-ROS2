"""Pure-numpy helpers shared by the colouriser, box detector and coloured BEV (no ROS imports)."""

import numpy as np

# camera_front of the rmf_owl model: 90 x 64 deg (RealSense D455 colour camera).
IMAGE_W, IMAGE_H = 1280, 800
FX, FY, CX, CY = 640.0, 640.0, 640.0, 400.0
# Camera sensor origin in base_link; the optical axis is +x of base_link.
CAMERA_OFFSET_M = np.array([0.18, 0.0, -0.025])
MIN_DEPTH_M = 0.3


def cloud_xyz(data: bytes, width: int, height: int, point_step: int, offsets: dict) -> np.ndarray:
    """Decode x, y, z of a PointCloud2 buffer to an (N, 3) float32 array without NaN/inf rows."""
    count = width * height
    raw = np.frombuffer(data, dtype=np.uint8, count=count * point_step).reshape(count, point_step)
    xyz = np.empty((count, 3), dtype=np.float32)

    for i, key in enumerate("xyz"):
        xyz[:, i] = raw[:, offsets[key]:offsets[key] + 4].copy().view(np.float32)[:, 0]
    return xyz[np.isfinite(xyz).all(axis=1)]


def project_to_image(points_base: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Project base_link points into the front camera; returns (u, v, is_visible) per point.

    Camera optical frame: z forward (= base_link x), x right (= -y), y down (= -z).
    """
    rel = points_base - CAMERA_OFFSET_M
    depth = rel[:, 0]
    in_front = depth > MIN_DEPTH_M
    safe = np.where(in_front, depth, 1.0)
    u = FX * (-rel[:, 1]) / safe + CX
    v = FY * (-rel[:, 2]) / safe + CY
    is_visible = in_front & (u >= 0) & (u < IMAGE_W) & (v >= 0) & (v < IMAGE_H)
    return u, v, is_visible


def in_sector(xyz: np.ndarray, h_fov_rad: float, v_fov_rad: float) -> np.ndarray:
    """Mask of finite points inside a sector around +x (planner kLidar angles)."""
    with np.errstate(invalid="ignore", divide="ignore"):
        r = np.linalg.norm(xyz, axis=1)
        is_in = (np.abs(np.arctan2(xyz[:, 1], xyz[:, 0])) <= h_fov_rad / 2.0) \
            & (np.abs(np.arcsin(xyz[:, 2] / r)) <= v_fov_rad / 2.0)
    return is_in & np.isfinite(xyz).all(axis=1)


def pack_rgb(rgb: np.ndarray) -> np.ndarray:
    """Pack (N, 3) uint8 RGB into the PCL float32 'rgb' field (0x00RRGGBB bit pattern)."""
    word = (rgb[:, 0].astype(np.uint32) << 16) | (rgb[:, 1].astype(np.uint32) << 8) \
        | rgb[:, 2].astype(np.uint32)
    return word.view(np.float32)


def unpack_rgb(packed: np.ndarray) -> np.ndarray:
    """Inverse of pack_rgb: (N,) float32 to (N, 3) uint8 RGB."""
    word = np.ascontiguousarray(packed, dtype=np.float32).view(np.uint32)
    return np.stack([(word >> 16) & 255, (word >> 8) & 255, word & 255], axis=1).astype(np.uint8)


# Coloured-cloud record: x y z (float32), rgb (packed float32), u v (uint16 pixel in /image).
COLORED_DTYPE = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<f4"),
                          ("u", "<u2"), ("v", "<u2")])


def make_colored_records(xyz: np.ndarray, rgb: np.ndarray, u: np.ndarray,
                         v: np.ndarray) -> np.ndarray:
    """Structured array of coloured points ready to be sent as PointCloud2 data."""
    out = np.empty(len(xyz), dtype=COLORED_DTYPE)
    out["x"], out["y"], out["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    out["rgb"] = pack_rgb(rgb)
    out["u"], out["v"] = u.astype(np.uint16), v.astype(np.uint16)
    return out


def update_color_mean(total: np.ndarray, count: np.ndarray, cells: np.ndarray,
                      rgb: np.ndarray) -> None:
    """Add RGB samples to per-cell running sums; total (C, 3) float64, count (C,), in place."""
    np.add.at(total, cells, rgb.astype(np.float64))
    np.add.at(count, cells, 1)


def mean_color(total: np.ndarray, count: np.ndarray, fallback: tuple) -> np.ndarray:
    """Per-cell mean RGB as uint8 (C, 3); cells without samples get the fallback colour."""
    out = np.empty(total.shape, dtype=np.uint8)
    out[:] = fallback
    has = count > 0
    out[has] = np.clip(np.rint(total[has] / count[has, None]), 0, 255).astype(np.uint8)
    return out
