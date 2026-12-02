"""Tests for the shared TSDF layer decoding used by the measurement nodes."""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/omniplanner_cmu/scripts"))

import tsdf_layer as Tsdf  # noqa: E402


def pack(distance: list[float], weight: list[float]) -> list[int]:
    """Build (distance, weight, color) uint32 triplets as voxblox_msgs/Block data."""
    words = np.zeros((len(distance), 3), dtype=np.uint32)
    words[:, 0] = np.asarray(distance, dtype=np.float32).view(np.uint32)
    words[:, 1] = np.asarray(weight, dtype=np.float32).view(np.uint32)
    return words.ravel().tolist()


def test_classes_split_on_threshold_and_weight():
    distance, weight = Tsdf.unpack_block(pack([0.1, 0.5, 0.5, -0.2], [1.0, 1.0, 0.0, 2.0]))
    threshold = Tsdf.occupancy_threshold(1.0, 0.3)

    assert Tsdf.is_occupied(distance, weight, threshold).tolist() == [True, False, False, True]
    assert Tsdf.is_free(distance, weight, threshold).tolist() == [False, True, False, False]


def test_voxel_centers_layout():
    centers = Tsdf.voxel_centers((1, -1, 0), 2, 0.5)

    assert centers.shape == (8, 3)
    assert centers[0].tolist() == [1.25, -0.75, 0.25]
    assert centers[1].tolist() == [1.75, -0.75, 0.25]
    assert centers[2].tolist() == [1.25, -0.25, 0.25]
    assert centers[4].tolist() == [1.25, -0.75, 0.75]
