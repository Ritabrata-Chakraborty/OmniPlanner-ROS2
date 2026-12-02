"""Decode voxblox TSDF layer blocks (shared by the measurement nodes); no ROS dependency."""

import numpy as np

MIN_WEIGHT = 1e-6
ACTION_RESET = 2


def unpack_block(data) -> tuple[np.ndarray, np.ndarray]:
    """Return (distance, weight) float32 arrays from (distance, weight, color) uint32 triplets."""
    words = np.asarray(data, dtype=np.uint32).reshape(-1, 3)
    return words[:, 0].view(np.float32), words[:, 1].view(np.float32)


def occupancy_threshold(factor: float, voxel_size_m: float) -> np.float32:
    """Distance threshold in float32, as voxblox: factor * voxel_size + 1e-6."""
    return np.float32(factor) * np.float32(voxel_size_m) + np.float32(1e-6)


def is_free(distance: np.ndarray, weight: np.ndarray, threshold: np.float32) -> np.ndarray:
    """Observed voxels farther than the threshold from a surface."""
    return (weight >= np.float32(MIN_WEIGHT)) & (distance > threshold)


def is_occupied(distance: np.ndarray, weight: np.ndarray, threshold: np.float32) -> np.ndarray:
    """Observed voxels within the threshold of a surface."""
    return (weight >= np.float32(MIN_WEIGHT)) & (distance <= threshold)


def voxel_centers(block_index: tuple[int, int, int], voxels_per_side: int,
                  voxel_size_m: float) -> np.ndarray:
    """Return (N, 3) voxel centres; voxblox linear index is x + vps * (y + vps * z)."""
    vps = voxels_per_side
    linear = np.arange(vps**3)
    local = np.stack([linear % vps, (linear // vps) % vps, linear // (vps * vps)], axis=1)
    origin = np.asarray(block_index, dtype=np.float64) * vps
    return (origin + local + 0.5) * voxel_size_m
