"""Tests for the generated box world: ground-truth schema, placement constraints, SDF."""

import json
import sys
from collections import Counter
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

import cmu_mesh as Mesh  # noqa: E402
import config as Config  # noqa: E402
import generate_boxes as Gen  # noqa: E402

EXTENT = Config.MAPS["cmu_indoor"]["bev_extent_m"]
HAS_MESH = (ROOT / Config.CMU_MESH_DIR / "indoor.dae").is_file()
needs_mesh = pytest.mark.skipif(not HAS_MESH, reason="CMU mesh not downloaded")


def boxes() -> list:
    return json.loads((ROOT / Config.BOXES_JSON).read_text())["boxes"]


def test_schema_and_colors():
    data = boxes()
    keys = {"name", "color", "x", "y", "z", "size_m", "rgb"}
    assert len(data) == len(Config.BOX_COLORS)
    assert all(set(b) == keys for b in data)
    assert Counter(b["color"] for b in data) == Counter(Config.BOX_COLORS)
    assert len({b["name"] for b in data}) == len(data)
    assert all(b["name"].startswith(b["color"] + "_box_") for b in data)
    assert all(b["size_m"] == Config.BOX_SIZE_M for b in data)


def test_separation_and_start_distance():
    xy = np.array([[b["x"], b["y"]] for b in boxes()])
    dist = np.linalg.norm(xy[:, None] - xy[None], axis=2) + np.eye(len(xy)) * 1e9
    assert dist.min() >= Config.BOX_MIN_SEP_M
    spawn = np.array(Config.MAPS["cmu_indoor"]["spawn_xyz_m"][:2])
    assert np.linalg.norm(xy - spawn, axis=1).min() >= Config.BOX_MIN_START_M


def test_same_color_boxes_are_far_apart():
    data = boxes()

    for i, a in enumerate(data):
        for b in data[:i]:
            if a["color"] == b["color"]:
                assert np.hypot(a["x"] - b["x"], a["y"] - b["y"]) >= Gen.SAME_COLOR_MIN_M


@needs_mesh
def test_wall_clearance_and_interior():
    tris = Mesh.load_triangles()
    floor_m = Mesh.floor_height_m(tris)
    clear = Mesh.clearance_m(Mesh.obstacle_grid(tris, EXTENT, Gen.RES_M, floor_m), Gen.RES_M)

    for b in boxes():
        row, col = Gen.to_px(b["x"], b["y"], EXTENT)
        assert clear[row, col] - 0.5 * b["size_m"] >= Config.BOX_MIN_WALL_M - 1e-6, b["name"]
        assert b["z"] == pytest.approx(floor_m + 0.5 * b["size_m"], abs=2e-3)

    # Inside the building = reachable from the spawn; the exterior is a different component.
    from scipy import ndimage
    labels, _ = ndimage.label(clear >= 0.4)
    start = Gen.to_px(*Config.MAPS["cmu_indoor"]["spawn_xyz_m"][:2], EXTENT)

    for b in boxes():
        assert labels[Gen.to_px(b["x"], b["y"], EXTENT)] == labels[start], b["name"]


@needs_mesh
def test_boxes_keep_corridors_open():
    tris = Mesh.load_triangles()
    blocked = Mesh.obstacle_grid(tris, EXTENT, Gen.RES_M, Mesh.floor_height_m(tris))
    from scipy import ndimage
    before = ndimage.distance_transform_edt(~blocked) * Gen.RES_M
    labels, _ = ndimage.label(before >= 0.5 * Config.BOX_MIN_CORRIDOR_M)

    for b in boxes():
        row, col = Gen.to_px(b["x"], b["y"], EXTENT)
        assert Gen.is_corridor_kept(blocked, labels, row, col), b["name"]


@needs_mesh
def test_generation_is_deterministic():
    tris = Mesh.load_triangles()
    is_blocked, cand, floor_m = Gen.find_candidates(tris, EXTENT)
    runs = []

    for _ in range(2):
        rng = np.random.default_rng(Config.BOX_SEED)
        pos = Gen.place_boxes(is_blocked, cand, EXTENT, rng)
        runs.append(Gen.build_boxes(pos, Gen.assign_colors(pos, rng), floor_m))
    assert runs[0] == runs[1]
    assert [(b["name"], b["x"], b["y"]) for b in runs[0]] == \
        [(b["name"], b["x"], b["y"]) for b in boxes()]


def test_sdf_is_original_plus_boxes():
    original = (ROOT / Gen.SOURCE_SDF).read_text()
    generated = (ROOT / Config.BOX_WORLD_SDF).read_text()
    assert generated == Gen.build_sdf(boxes())
    head = original.rsplit("  </world>", 1)[0]
    assert generated.startswith(head)

    for b in boxes():
        assert f'<model name="{b["name"]}">' in generated


def test_map_entry_matches_cmu_indoor():
    base, boxed = Config.MAPS["cmu_indoor"], Config.MAPS["cmu_indoor_boxes"]

    for key in ("spawn_xyz_m", "spawn_yaw_rad", "base_config", "bev_extent_m", "has_cam_pitch"):
        assert base[key] == boxed[key]
