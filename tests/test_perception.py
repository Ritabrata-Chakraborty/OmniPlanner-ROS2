"""Tests for projection, colour averaging, BEV pixel conversion and box detection (no ROS)."""

import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/omniplanner_cmu/scripts"))
sys.path.insert(0, str(ROOT / "scripts"))

import box_detection as Det  # noqa: E402
import perception_utils as Perc  # noqa: E402
import region as Region  # noqa: E402

FLOOR = -0.006


def test_point_on_optical_axis_projects_to_principal_point():
    point = np.array([[0.18 + 5.0, 0.0, -0.025]])
    u, v, is_visible = Perc.project_to_image(point)
    assert is_visible[0]
    assert u[0] == pytest.approx(Perc.CX)
    assert v[0] == pytest.approx(Perc.CY)


def test_left_and_up_points_move_to_smaller_pixels():
    # base_link: +y is left, +z is up; at depth 5 m, 1 m offsets.
    point = np.array([[5.18, 1.0, -0.025 + 1.0]])
    u, v, is_visible = Perc.project_to_image(point)
    assert is_visible[0]
    assert u[0] == pytest.approx(Perc.CX - Perc.FX * 1.0 / 5.0)
    assert v[0] == pytest.approx(Perc.CY - Perc.FY * 1.0 / 5.0)


def test_points_behind_or_outside_are_not_visible():
    points = np.array([[-2.0, 0.0, 0.0], [5.0, 20.0, 0.0], [0.2, 0.0, 0.0]])
    _, _, is_visible = Perc.project_to_image(points)
    assert not is_visible.any()


def test_rgb_pack_roundtrip():
    rgb = np.array([[255, 0, 0], [12, 200, 7], [0, 0, 255]], dtype=np.uint8)
    assert (Perc.unpack_rgb(Perc.pack_rgb(rgb)) == rgb).all()


def test_color_mean_update_and_fallback():
    total, count = np.zeros((4, 3)), np.zeros(4, dtype=np.int64)
    Perc.update_color_mean(total, count, np.array([1, 1, 2]),
                           np.array([[100, 0, 0], [200, 100, 0], [0, 0, 50]], dtype=np.uint8))
    Perc.update_color_mean(total, count, np.array([1]), np.array([[0, 20, 30]], dtype=np.uint8))
    out = Perc.mean_color(total, count, (255, 255, 255))
    assert out[1].tolist() == [100, 40, 10]
    assert out[2].tolist() == [0, 0, 50]
    assert out[0].tolist() == [255, 255, 255]
    assert count.tolist() == [0, 3, 1, 0]


def test_box_world_px_roundtrip():
    extent = (-5.0, -32.0, 131.0, 73.0)
    u, v = Region.world_to_px(31.0, 50.0, extent, 0.1)
    assert (u, v) == pytest.approx((360.0, 230.0))
    assert Region.px_to_world(u, v, extent, 0.1) == pytest.approx((31.0, 50.0))


def test_color_masks_separate_primary_colors():
    image = np.full((60, 120, 3), (200, 200, 200), np.uint8)
    image[10:50, 10:30] = (220, 20, 20)
    image[10:50, 50:70] = (20, 30, 220)
    image[10:50, 90:110] = (20, 180, 40)
    masks = Det.color_masks(image)
    assert masks["red"][30, 20] and not masks["red"][30, 60]
    assert masks["blue"][30, 60] and masks["green"][30, 100]
    assert not masks["gray"][30, 20]


def box_points(cx: float, cy: float, faces: str = "xy") -> np.ndarray:
    """Points on the -x and -y side faces (seen from the south-west) and the top of a 0.6 m box."""
    g = np.linspace(-0.3, 0.3, 8)
    z = np.linspace(FLOOR + 0.1, FLOOR + 0.6, 6)
    side_x = [(cx - 0.3, cy + a, b) for a in g for b in z]
    side_y = [(cx + a, cy - 0.3, b) for a in g for b in z]
    top = [(cx + a, cy + b, FLOOR + 0.6) for a in g for b in g]
    return np.array(side_x + side_y + top, dtype=np.float32)


def test_tracker_accepts_box_and_locates_it():
    tracker = Det.BoxTracker(FLOOR, 30, 1.0, 0.6)
    tracker.update("red", box_points(10.0, 5.0), np.array([6.0, 1.0]), 1.0)
    tracker.update("red", box_points(10.05, 5.0), np.array([6.0, 1.0]), 2.0)
    assert tracker.detections() == []  # only two frames so far
    tracker.update("red", box_points(10.0, 5.05), np.array([6.0, 1.0]), 3.0)
    found = tracker.detections()
    assert len(found) == 1 and found[0]["name"] == "red_box_1"
    assert np.hypot(found[0]["x"] - 10.0, found[0]["y"] - 5.0) < 0.2
    assert found[0]["lidar_support_points"] >= 30


def test_tracker_merges_close_and_separates_far_boxes():
    tracker = Det.BoxTracker(FLOOR, 30, 1.0, 0.6)

    for _ in range(3):
        tracker.update("blue", box_points(10.0, 5.0), np.array([6.0, 1.0]), 1.0)
        tracker.update("blue", box_points(20.0, 5.0), np.array([16.0, 1.0]), 1.0)
    assert [d["name"] for d in tracker.detections()] == ["blue_box_1", "blue_box_2"]


def test_tracker_rejects_wall_floor_and_sparse_clusters():
    tracker = Det.BoxTracker(FLOOR, 30, 1.0, 0.6)
    wall = np.array([(x, 3.0, z) for x in np.linspace(0, 6, 60) for z in np.linspace(0, 3, 30)],
                    dtype=np.float32)
    floor = np.array([(x, y, FLOOR) for x in np.linspace(0, 1, 20) for y in np.linspace(0, 1, 20)],
                     dtype=np.float32)
    tracker.update("gray", wall, np.array([3.0, 0.0]), 1.0)
    tracker.update("gray", floor, np.array([3.0, 0.0]), 1.0)
    tracker.update("red", box_points(10.0, 5.0)[:12], np.array([6.0, 1.0]), 1.0)
    assert tracker.detections() == []


def test_in_sector_uses_planner_angles():
    points = np.array([[5, 0, 0], [5, 3, 0], [5, 4, 0], [-5, 0, 0], [5, 0, 2], [5, 0, 3],
                       [np.inf, 0, 0], [np.nan, 0, 0]], dtype=np.float32)
    mask = Perc.in_sector(points, np.radians(66.0), np.radians(52.0))
    assert mask.tolist() == [True, True, False, False, True, False, False, False]
