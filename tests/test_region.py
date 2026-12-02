"""Tests for the BEV pixel/world conversion and the exploration-rectangle extension."""

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

import config as Config  # noqa: E402
import region as Region  # noqa: E402

EXTENT = (-5.0, -32.0, 131.0, 73.0)
RES = 0.1
LEFT_WING = (20, 180, 410, 950)


def test_image_size_matches_config_extent():
    assert Region.image_size_px(EXTENT, RES) == (1360, 1050)
    extent = Config.MAPS["cmu_indoor"]["bev_extent_m"]
    assert Region.image_size_px(extent, Config.BEV_RESOLUTION_M) == (1360, 1050)


def test_world_px_round_trip():
    u, v = Region.world_to_px(0.0, 0.0, EXTENT, RES)
    assert (u, v) == pytest.approx((50.0, 730.0))

    x, y = Region.px_to_world(u, v, EXTENT, RES)
    assert (x, y) == pytest.approx((0.0, 0.0))


def test_px_axes_orientation():
    u0, v0 = Region.world_to_px(0.0, 0.0, EXTENT, RES)
    u1, v1 = Region.world_to_px(1.0, 1.0, EXTENT, RES)
    assert u1 > u0
    assert v1 < v0


def test_rect_to_bound_left_wing():
    bound = Region.rect_to_bound_m(LEFT_WING, EXTENT, RES)
    assert bound == pytest.approx((-3.0, -22.0, 36.0, 55.0))


def test_robot_inside_rect_keeps_rect():
    region = Region.plan_region(LEFT_WING, (0.0, 0.0), EXTENT, RES, 3.0)
    assert region["applied_px"] == list(map(float, LEFT_WING))
    assert region["robot_px"] == pytest.approx([50.0, 730.0])
    assert region["bound_xyxy_m"] == pytest.approx([-3.0, -22.0, 36.0, 55.0])


def test_robot_near_edge_extends_rect_by_margin():
    # Robot at x = -2 m: 3 m margin (30 px) pushes x1 from 20 to u - 30 = 0.
    region = Region.plan_region(LEFT_WING, (-2.0, 0.0), EXTENT, RES, 3.0)
    assert region["applied_px"] == pytest.approx([0.0, 180.0, 410.0, 950.0])


def test_robot_outside_rect_extends_per_axis():
    region = Region.plan_region((600, 100, 800, 300), (0.0, 0.0), EXTENT, RES, 3.0)
    x1, y1, x2, y2 = region["applied_px"]
    assert (x1, x2) == pytest.approx((20.0, 800.0))
    assert (y1, y2) == pytest.approx((100.0, 760.0))


def test_extension_is_clipped_to_image():
    size = (1360, 1050)
    rect = Region.extend_rect((100, 100, 200, 200), (5.0, 1045.0), 30.0, size)
    assert rect == (0.0, 100.0, 200.0, 1050.0)


def test_check_rect_rejects_bad_rects():
    size = (1360, 1050)
    for rect in ((10, 10, 10, 20), (30, 10, 20, 20), (10, 30, 20, 20), (-1, 0, 5, 5),
                 (0, 0, 1361, 5), (0, 0, 5, 1051)):
        with pytest.raises(ValueError):
            Region.check_rect(rect, size)

    Region.check_rect((0, 0, 1360, 1050), size)
